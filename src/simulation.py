"""Make the simulation one turn at time through the simulation engine."""

from .model_drone import Drone
from .model_node import Node, NodeType
from typing import List, Dict, Tuple, Set


class Simulation:
    """Execute and validate any simulation, one turn at time.

    The engine trusts a solver only to the extent of executing the
    moves it is given; it never plans a route itself. Each call to
    :meth:`run_turn` advances the simulation by exactly one turn: it
    lands any drones whose restricted-zone transit has elapsed,
    applies the newly planned departures, re-checks zone capacity,
    and returns the formatted log line for that turn.
    """

    def __init__(self, drones: List[Drone], end_node: Node) -> None:
        """Initialize the engine for a fresh simulation.

        Args:
            drones: Every drone to simulate. Must be non-empty, since
                the first drone's location is used to infer
                ``start_node``; all drones are expected to share that
                same starting zone.
            end_node: The zone that marks delivery.
        """
        self.drones = drones
        self.end_node = end_node
        self.start_node = drones[0].location
        self.turn = 0
        self.in_transit: Dict[int, Node] = {}
        self.delivered_ids: Set[int] = set()

    def _processed_landings(
            self,
            logs: List[Tuple[int, str]],
            processed: Set[int]
    ) -> None:
        """Land every drone whose restricted-zone transit has elapsed.

        A drone enters :attr:`in_transit` on the turn it starts
        moving into a restricted zone and is popped out of it here,
        exactly one turn later: its ``location`` is updated to the
        destination, a ``D<id>-<zone>`` entry is appended to the
        log, and if that destination is ``end_node`` the drone is
        marked delivered. The drone's id is also recorded in
        ``processed`` so a redundant planned move for the same drone
        this turn (see the solver's ``get_next_moves``) is skipped
        instead of double-processed.

        Args:
            logs: The turn's running list of ``(drone_id, log_text)``
                pairs; appended to in place.
            processed: The set of drone ids already handled this
                turn; updated in place.
        """
        landing_ids = list(self.in_transit.keys())
        landing_ids = list(self.in_transit.keys())
        for drone_id in landing_ids:
            target = self.in_transit.pop(drone_id)
            drone = next(d for d in self.drones if d.drone_id == drone_id)
            drone.location = target

            logs.append((drone.drone_id, f"{drone.name}-{target.name}"))
            processed.add(drone_id)

            if target.name == self.end_node.name:
                self.delivered_ids.add(drone_id)

    def _process_departures(
        self,
        moves: Dict[int, Node],
        logs: List[Tuple[int, str]],
        processed: Set[int]
    ) -> None:
        """Apply this turn's newly planned moves.

        For each drone with a planned move that has not already been
        handled this turn (by a landing, or by already being
        delivered): a move into a non-restricted zone is applied
        immediately, updating ``location`` and logging
        ``D<id>-<zone>``; a move into a restricted zone instead
        parks the drone in :attr:`in_transit` and logs
        ``D<id>-<connection>``, since it will not actually arrive
        until next turn's call to :meth:`_process_landings`. A
        "move" whose target equals the drone's current zone (which
        can happen when the solver's plan queue is just catching up
        to an already-completed restricted transit; see the solver's
        ``get_next_moves``) is silently skipped, since it represents
        no real movement.
        """
        for drone_id, target in moves.items():
            if drone_id in self.delivered_ids or drone_id in processed:
                continue

            drone = next(d for d in self.drones if d.drone_id == drone_id)
            origin = drone.location

            if isinstance(origin, Node) and origin.name == target.name:
                continue

            if target.node_type == NodeType.RESTRICTED:
                connection_name = "-".join(sorted([origin.name, target.name]))
                self.in_transit[drone_id] = target
                logs.append(
                    (drone.drone_id, f"{drone.name}-{connection_name}"))
            else:
                drone.location = target
                logs.append((drone.drone_id, f"{drone.name}-{target.name}"))
                if target.name == self.end_node.name:
                    self.delivered_ids.add(drone.drone_id)

    def _validate_capacities(self) -> None:
        """Re-check every zone's occupancy against its ``max_drones``.

        Counts, per zone, how many drones currently sit there after
        this turn's landings and departures have both been applied.
        A drone in transit occupies no zone (it is "on" a connection,
        not in a node) and is excluded, as is any already-delivered
        drone. The start and end zones are exempt from any limit per
        the subject's rules, regardless of what ``max_drones`` value
        their map line declared. This check is independent of the
        solver: it exists so that a solver mistake produces an
        immediate, clearly attributed error instead of a silently
        invalid simulation.

        Raises:
            RuntimeError: As soon as any single non-exempt zone's
                count exceeds its ``max_drones``, naming the zone and
                the drone whose arrival pushed it over the limit.
        """
        occupancy: Dict[str, int] = {}
        for d in self.drones:
            if d.drone_id in self.delivered_ids \
                    or d.drone_id in self.in_transit:
                continue
            loc = d.location
            if (
                isinstance(loc, Node) and
                loc.name != self.start_node.name and
                loc.name != self.end_node.name
            ):
                occupancy[loc.name] = occupancy.get(loc.name, 0) + 1
                if occupancy[loc.name] > loc.max_drones:
                    raise RuntimeError(
                        f"Simulation Error: {loc.name} capacity exceeded"
                        f"by Drone {d.drone_id}"
                    )

    def run_turn(self, planned_moves: Dict[int, Node]) -> str:
        """Advance the simulation by one turn and return its log line.

        Processing happens in a fixed order, matching the subject's
        "movers free up space the same turn" rule: landings are
        resolved first (freeing the zones they vacate), then the
        newly planned departures are applied, and only then is zone
        capacity checked, once, against the turn's final state. Any
        drone already delivered, or already handled this turn by a
        landing, is skipped if it also appears in ``planned_moves``
        (this happens naturally for the second, redundant move a
        restricted-zone transit generates; see the solver's
        ``get_next_moves``).

        Returns:
            str: The turn's log line: every ``D<id>-<zone>`` (a
            normal or priority arrival, or a restricted zone landing)
            and ``D<id>-<connection>`` (a drone newly committed to a
            restricted-zone transit) entry for this turn, space
            separated and sorted by drone id. Empty if no drone moved
            or landed this turn.
        """
        self.turn += 1
        turn_logs_data: List[Tuple[int, str]] = []
        processed_this_turn: Set[int] = set()

        self._processed_landings(turn_logs_data, processed_this_turn)
        self._process_departures(
            planned_moves, turn_logs_data, processed_this_turn
        )
        self._validate_capacities()

        sorted_logs = [
            log_str for _, log_str in sorted(
                turn_logs_data, key=lambda item: item[0]
            )
        ]

        return " ".join(sorted_logs)

    @property
    def all_arrived(self) -> bool:
        """Report whether every drone has reached the end zone.

        Returns:
            bool: ``True`` once :attr:`delivered_ids` contains every
            drone's id, which is also the signal the main loop in
            ``fly_in.py`` uses to stop calling :meth:`run_turn`.
        """
        return len(self.delivered_ids) == len(self.drones)
