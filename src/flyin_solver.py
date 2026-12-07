"""Slove the pathfinding using BFS, Dijktra and A* algorithms."""

from typing import Dict, List, Tuple, Deque
import heapq
import itertools
from collections import deque
from src.model_connection import ConnectionNode
from src.model_drone import Drone
from src.model_node import Node, NodeType


class FlySolver:
    """Plays and replays a full mutli-drone route on a time-expanded graph.

    A plain graph search cannot express "this zone is full on turn
    7", so every search here runs over states of the form
    ``(zone, turn)`` instead of over zones alone. Drones are planned
    one at a time, in the order the caller supplies them to
    :meth:`_plan_all_flights` (indirectly, via :meth:`get_next_moves`
    on its first call): each drone's A* search is run against the
    reservations left behind by every drone planned before it, and
    then writes its own reservations for the drones planned after it.
    This is the prioritized, cooperative pathfinding scheme described
    by Silver (2005). Because every drone shares the same start and
    goal, the planning order only decides which drone id is assigned
    which path, never the number of turns the whole swarm needs.

    The plan is computed exactly once, the first time
    :meth:`get_next_moves` is called, and cached in
    :attr:`master_plan`; nothing is ever replanned mid-simulation.

    Attributes:
        nodes: Every zone in the map, keyed by name, as supplied at
            construction.
        connections: Every connection in the map, as supplied at
            construction.
        adj: The adjacency list built from ``connections`` by
            :meth:`_build_adjacency`, used by every search.
        node_reservations: Maps ``(zone_name, turn)`` to how many
            drones already planned are occupying that zone during
            that turn. Rebuilt from scratch at the start of each
            :meth:`_plan_all_flights` call.
        link_reservations: Maps ``(connection_name, turn)`` to how
            many drones already planned are traversing that
            connection during that turn. Rebuilt alongside
            ``node_reservations``.
        master_plan: Maps each drone's id to its full path, one
            :class:`~src.models.node.Node` entry per turn. Populated
            once by :meth:`_plan_all_flights` and then drained one
            entry at a time by :meth:`get_next_moves`.
        has_planned: ``True`` once :meth:`_plan_all_flights` has run,
        so :meth:`get_next_moves` never plans a second time.
    """

    def __init__(
            self, nodes: Dict[str, Node], connections: List[ConnectionNode]
    ) -> None:
        """Build the adjacency List and reset all planning state.

        Args:
            nodes: Every zone in the map, keyed by name.
            connections: Every connection in the map.
        """
        self.nodes = nodes
        self.connections = connections
        self.adj = self._build_adjency()

        self.node_reservations: Dict[Tuple[str, int], int] = {}
        self.link_reservations: Dict[Tuple[str, int], int] = {}
        self.master_plan: Dict[int, List[Node]] = {}
        self.has_planned = False

    def _build_adjency(self) -> Dict[str, List[Tuple[Node, ConnectionNode]]]:
        """Build a zone-name-keyed adjacency List from ``connections``.

        Each connection is undirected, so it contributes one entry to
        each of its two endpoints' lists: one pointing at the other
        endpoint's Node together with the Connection itself (needed
        later for its name and ``max_link_capacity``).

        Returns:
            Dict[str, List[Tuple[Node, Connection]]]: For every zone
            name, the list of ``(neighbor_node, connection)`` pairs
            reachable from it in one hop. Every zone in ``self.nodes``
            is present as a key, even one with no connections at all
            (mapped to an empty list).
        """
        adjacent: Dict[str, List[Tuple[Node, ConnectionNode]]] = {
            name: [] for name in self.nodes
        }
        for con in self.connections:
            adjacent[con.node_a.name].append((con.node_b, con))
            adjacent[con.node_b.name].append((con.node_a, con))
        return adjacent

    def _get_connection_name(self, name_a: str, name_b: str) -> str:
        """Build the canonical, order-independent name for a connection.

        Args:
            name_a: One endpoint's zone name.
            name_b: The other endpoint's zone name.

        Returns:
            str: The two names joined by a dash, alphabetically
            smaller name first, matching
            :attr:`~src.models.connection.Connection.name` exactly so
            the two can be compared and used interchangeably as
            reservation-table keys.
        """
        names = sorted([name_a, name_b])
        return f"{names[0]}-{names[1]}"

    def _is_reacheable(self, start_node: Node, end_node: Node) -> bool:
        """Run the BFS for searching if map is possible to navigate.

        Check, ignoring time ans capacity, whether a path can exist.
        Runs a plain breadth-first search over non-blocked zones. This
        is intentionally a much cheaper check than a full time-space
        search: its only job is to fail fast, with a clear error,
        when the destination is structurally unreachable (for example
        walled off entirely by blocked zones), instead of letting
        :meth:`_find_time_space_path` search forever across an
        ever-growing turn horizon for a path that can never exist at
        any turn.

        Args:
            start_node: The zone to search from.
            end_node: The zone to search for.

        Returns:
            bool: ``True`` if ``end_node`` is reachable from
            ``start_node`` using only non-blocked zones, regardless
            of any zone or connection capacity; ``False`` otherwise.
        """
        visited = {start_node.name}
        queue: Deque[str] = deque([start_node.name])
        while queue:
            current = queue.popleft()
            if current == end_node.name:
                return True
            for neighbor, _ in self.adj[current]:
                if (
                    neighbor.node_type != NodeType.BLOCKED and
                    neighbor.name not in visited
                ):
                    visited.add(neighbor.name)
                    queue.append(neighbor.name)
        return False

    def _compute_heuristics(self, end_node: Node) -> Dict[str, int]:
        """Compute an admissible A* heuristic: true cost-to-goal in turns.

        Runs a reverse Dijkstra search from ``end_node`` over the
        static graph, ignoring reservations entirely (this heuristic
        is shared by every drone's search and computed only once per
        :meth:`_plan_all_flights` call). Because the search runs
        backwards, relaxing an edge from ``y`` to a neighbor ``x``
        uses ``y.cost`` as the edge weight: that is the true turn
        cost of the forward move ``x -> y``, since a zone's ``cost``
        is charged on arrival, not on departure. The result is exact,
        not merely a lower bound in the usual approximate sense: it
        is the minimum number of turns to reach ``end_node`` from
        each zone if no other drone or capacity limit existed, which
        makes it both admissible and consistent for the per-drone
        search in :meth:`_find_time_space_path`.

        Args:
            end_node: The zone every drone is ultimately routed
                toward.

        Returns:
            Dict[str, int]: For every zone reachable from
            ``end_node`` through non-blocked zones, its minimum
            turn-cost distance to ``end_node``. A zone absent from
            the result (unreachable, or blocked) is treated by
            callers as having a large fallback distance rather than
            being looked up directly.
        """
        distances: Dict[str, int] = {end_node.name: 0}
        heap: List[Tuple[int, str]] = [(0, end_node.name)]

        while heap:
            dist, current_name = heapq.heappop(heap)
            if dist > distances.get(current_name, dist):
                continue
            step_cost = self.nodes[current_name].cost
            for neighbor, _ in self.adj[current_name]:
                if neighbor.node_type == NodeType.BLOCKED:
                    continue
                new_dist = dist + step_cost
                if new_dist < distances.get(neighbor.name, new_dist + 1):
                    distances[neighbor.name] = new_dist
                    heapq.heappush(heap, (new_dist, neighbor.name))
        return distances

    def _reserve(self, start: Node, path: List[Node]) -> None:
        """Record one drone's finished path in the reservation tables.

        Walks ``path`` turn by turn (entry ``idx`` corresponds to
        turn ``idx + 1``) and, for each entry, either books a zone
        occupancy or a connection traversal:

        * If the entry repeats the previous zone, the drone is either
          waiting in place, or this is the second (arrival) entry of
          a restricted-zone transit; either way it occupies that zone
          during this turn, so ``node_reservations`` is incremented.
        * Otherwise the drone is moving from the previous zone to
          this one, so ``link_reservations`` is incremented for the
          connection between them on this departure turn. If the
          destination is not restricted, the move also completes
          within this single turn, so ``node_reservations`` is
          additionally incremented for the destination: the drone is
          occupying it starting this very turn. If the destination
          is restricted, no node reservation is made yet, since the
          drone will not actually be sitting in that zone until the
          second path entry (the next turn) handles it via the first
          bullet above.

        Args:
            start: The zone the drone began this path from (its
                location at the time planning started).
            path: The drone's full path, one Node per turn, as
                returned by :meth:`_find_time_space_path`.
        """
        current_node = start
        for index, target, in enumerate(path):
            turn = index + 1
            if target.name == current_node.name:
                res_key = (current_node.name, turn)
                self.node_reservations[res_key] = (
                    self.node_reservations.get(res_key, 0) + 1
                )
            else:
                connection_name = self._get_connection_name(
                    current_node.name, target.name
                )
                c_key = (connection_name, turn)
                self.link_reservations[c_key] = (
                    self.link_reservations.get(c_key, 0) + 1
                )

                if target.node_type != NodeType.RESTRICTED:
                    res_key = (target.name, turn)
                    self.node_reservations[res_key] = (
                        self.node_reservations.get(res_key, 0) + 1
                    )
                current_node = target

    def _plan_every_flight(self, drones: List[Drone], end_node: Node) -> None:
        """Plan a complete, conflict-free route for every drone.

        All drones share the same start and goal, so they are
        interchangeable: the planning order only changes which drone
        gets which path, never the number of turns. A single pass is
        enough, in the order ``drones`` is given. A reachability
        check runs first so an impossible map fails fast with a
        clear message rather than letting the per-drone search run
        indefinitely. The admissible heuristic from
        :meth:`_precompute_heuristics` is then computed once and
        reused by every drone's search. Each drone is planned in turn
        against the reservations left by every drone before it, and
        immediately reserves its own path via :meth:`_reserve` so the
        next drone's search sees it.

        Args:
            drones: Every drone to plan a route for. May be empty, in
                which case this is a no-op beyond marking the (empty)
                plan as complete.
            end_node: The zone every drone must reach.

        Raises:
            ValueError: If ``end_node`` is not reachable from the
                drones' shared start zone at all (ignoring capacity),
                or if, despite being structurally reachable, no
                capacity-respecting path could be found for some
                drone given the reservations left by drones planned
                before it.
        """
        if not drones:
            self.master_plan = {}
            self.has_planned = True
            return

        start_node = drones[0].location
        if not self._is_reacheable(start_node, end_node):
            raise ValueError(
                "Error: Destination zone is mathematically unreachable."
            )
        heuristics = self._compute_heuristics(end_node)
        self.node_reservations = {}
        self.link_reservations = {}
        plan: Dict[int, List[Node]] = {}

        for drone in drones:
            path = self._find_time_space_path(
                drone.location, end_node, 0, heuristics
            )
            if not path:
                raise ValueError(
                    f"Error: no valid path found for drone {drone.drone_id}."
                )
            plan[drone.drone_id] = path
            self._reserve(drone.location, path)

        self.master_plan = plan
        self.has_planned = True

    def _find_time_space_path(
            self,
            start_node: Node,
            end_node: Node,
            start_turn: int,
            heuristics: Dict[str, int]
    ) -> List[Node]:
        """Run the A* algo for one drone over the time-expanded graph.

        Each heap entry is
        ``(f_score, neg_prio, turns_taken, curr_turn, id, curr_name,
        path)``. Python compares tuples left to right, so the heap
        orders candidates by: the A* f-score (turns taken so far plus
        the admissible heuristic to the goal) first; then, among
        ties, by how many priority zones the path has crossed so far
        (``neg_prio``, which is decremented, i.e. made more
        negative, every time a priority zone is entered, so a lower,
        more negative value sorts first and wins ties); then by
        ``curr_turn``; then by a monotonically increasing ``id`` from
        ``itertools.count()``, which breaks any remaining tie in
        first-pushed-first-popped order and keeps results
        deterministic. From each popped ``(zone, turn)`` state, two
        kinds of move are tried:

        * Wait in place for one turn, allowed unconditionally at the
          start zone, and elsewhere only if the zone has room for one
          more drone on the next turn.
        * Move to each non-blocked neighbor, allowed only if the
          neighbor has room on its arrival turn (always allowed for
          the end zone, which is capacity-exempt) and the connection
          itself has room on the turn the trip departs. A restricted
          neighbor costs 2 turns and commits the drone for both: this
          is why only the departure turn's link reservation is
          checked here, matching how :meth:`_reserve` records it.

        A visited set on ``(zone, turn)`` prevents re-expanding a
        state already popped, since the first time any state is
        popped it is guaranteed to be via its lowest-f-score path.
        The search returns as soon as the end zone is popped.

        Args:
            start: The zone this drone currently occupies.
            end: The zone this drone must reach.
            start_turn: The turn number this drone's search begins
                at. Always 0 for every call in this codebase (every
                drone starts planning from turn 0), but accepted as a
                parameter in case a future caller needs to begin a
                search mid-simulation.
            heuristics: The precomputed turn-cost-to-``end`` for every
                zone, from :meth:`_precompute_heuristics`. A zone
                missing from this mapping is treated as having a
                large (effectively infinite) distance, which simply
                deprioritizes it rather than excluding it outright.

        Returns:
            List[Node]: The drone's full path, one entry per turn
            (two consecutive identical entries for a restricted-zone
            arrival, as described on :meth:`_reserve`), or an empty
            list if no reservation-respecting path to ``end`` exists
            at all.
        """
        counter = itertools.count()
        start_h = heuristics.get(start_node.name, 9999)
        pq: List[Tuple[int, int, int, int, int, str, List[Node]]] = [
            (start_h, 0, 0, start_turn, next(counter), start_node.name, [])
        ]
        visited = set()

        while pq:
            (f_score, neg_prio, turns_taken, current_turn, _,
                current_name, path) = heapq.heappop(pq)
            state = (current_name, current_turn)

            if state in visited:
                continue
            visited.add(state)

            if current_name == end_node.name:
                return path

            current_node_obj = self.nodes[current_name]
            node_cap = self.node_reservations.get(
                (current_name, current_turn + 1), 0
            )

            if (
                current_name == start_node.name or
                node_cap < current_node_obj.max_drones
            ):
                h_score = heuristics.get(current_name, 9999)
                heapq.heappush(pq, (
                    turns_taken + 1 + h_score, neg_prio, turns_taken + 1,
                    current_turn + 1, next(counter), current_name,
                    path + [current_node_obj]
                ))

            for neighbor, conn in self.adj[current_name]:
                if neighbor.node_type == NodeType.BLOCKED:
                    continue

                arrival_turn = current_turn + neighbor.cost
                next_node_cap = self.node_reservations.get(
                    (neighbor.name, arrival_turn), 0
                )

                has_room = (
                    neighbor.name == end_node.name or
                    next_node_cap < neighbor.max_drones
                )

                link_used = self.link_reservations.get(
                    (conn.connection_name, current_turn + 1), 0
                )
                link_ok = link_used < conn.max_capacity

                if has_room and link_ok:
                    new_prioritary = neg_prio
                    if neighbor.node_type == NodeType.PRIORITY:
                        new_prioritary -= 1

                    h_score = heuristics.get(neighbor.name, 9999)
                    new_g = turns_taken + neighbor.cost
                    new_f = new_g + h_score

                    heapq.heappush(pq, (
                        new_f, new_prioritary, new_g, arrival_turn,
                        next(counter), neighbor.name,
                        path + [neighbor] * neighbor.cost
                    ))

        return []

    def get_next_moves(
        self, drones: List[Drone], end_node: Node
    ) -> Dict[int, Node]:
        """Return this turn's move for every drone, planning once if needed.

        On its very first call, triggers :meth:`_plan_all_flights` to
        compute and cache the full swarm plan; every later call just
        reads from the cache. For each drone not already at
        ``end_node``, pops the next entry off that drone's remaining
        path in :attr:`master_plan`. If the popped entry differs from
        the drone's current zone, it becomes a real move for this
        turn; if it matches (which happens for a wait entry, or for
        the second of a restricted zone's two identical path entries,
        since the engine only updates a drone's location once it
        actually lands), nothing is added for that drone this turn,
        which is exactly how a wait or an already-resolved landing
        should be represented: as no move at all. Either way, the
        entry is always popped, which is what keeps each drone's
        remaining path in sync with the number of turns that have
        actually elapsed.

        Args:
            drones: The live drones, in any order. Each one's current
                ``location`` is read to decide whether its next
                planned step is a real move.
            end_node: The zone that marks delivery; used only to skip
                drones that have already arrived.

        Returns:
            Dict[int, Node]: The target zone for every drone with a
            real move to make this turn, keyed by drone id. A drone
            waiting, already delivered, or mid-transit toward a
            restricted zone it already committed to is simply absent
            from this mapping.
        """
        if not self.has_planned:
            self._plan_every_flight(drones, end_node)

        moves: Dict[int, Node] = {}
        for drone in drones:
            if (
                isinstance(drone.location, Node) and
                drone.location.name == end_node.name
            ):
                continue

            plan = self.master_plan.get(drone.drone_id, [])
            if plan:
                next_target = plan[0]
                if drone.location.name != next_target.name:
                    moves[drone.drone_id] = next_target
                self.master_plan[drone.drone_id].pop(0)

        return moves
