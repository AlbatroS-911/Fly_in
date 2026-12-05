from typing import Dict, List, Tuple, Deque
import heapq
import itertools
from collections import deque
from src.model_connection import ConnectionNode
from src.model_drone import Drone
from src.model_node import Node, NodeType


class FlySolver:
    """Plays and replays a full mutli-drone route on a time-expanded graph."""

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
        """Build a zone-name-keyed adjacency List from ``connections``"""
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
        """The BFS for searching if map is possible to navigate.
        Check, ignoring time ans capacity, whether a path can exist.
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
        """Compute an admissible A* heuristic: true cost-to-goal in turns."""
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
        """Plan a complete, conflict-free route for every drone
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
        """Run the A* algo for one drone over the time-expanded graph
        `(zone, turn)``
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
        """Return this turn's move for every drone, planning once if needed"""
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
