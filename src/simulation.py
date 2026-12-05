
from .model_drone import Drone
from .model_node import Node, NodeType
from typing import List, Dict, Tuple, Set


class Simulation:
    """Execute and validate any simulation, one turn at time."""

    def __init__(self, drones: List[Drone], end_node: Node) -> None:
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
        return len(self.delivered_ids) == len(self.drones)
