"""Cointain the Drone class to instaciate drone model."""

from pydantic import BaseModel, Field

from .model_node import Node


class Drone(BaseModel):
    """A single drone moving through the zone network.

    Unlike :class:`~src.models.node.Node`, a Drone is genuinely
    mutable during the simulation: :class:`SimulationEngine` reassigns
    ``location`` every time the drone lands in a new zone. Everything
    else about a drone (its identity) never changes after creation.

    Attributes:
        id: The drone's unique, 1-based identifier. Used to build its
            display name and to key every per-drone structure in the
            solver and engine (``master_plan``, ``in_transit``,
            ``delivered_ids``, and so on).
        location: The :class:`~src.models.node.Node` the drone
            currently occupies. All drones share the same start
            node on construction. While a drone is mid-transit
            toward a restricted zone, this still points at the
            zone it departed from; it is only updated the turn the
            drone actually lands.
    """

    drone_id: int = Field(..., ge=1)
    location: Node

    @property
    def name(self) -> str:
        """Return the drone's display name used in simulation logs.

         Returns:
        str: ``"D"`` followed by the drone's id, for example
        ``"D1"``. This is exactly the prefix expected by the
        subject's output format (``D<ID>-<zone>``).
        """
        return f"D{self.drone_id}"

    class Config:
        """Pydantic configuration.

        ``arbitrary_types_allowed = True`` is required because
        ``location`` is a nested Pydantic model (:class:`Node`)
        referenced by identity rather than copied, which is what lets
        the engine and solver compare locations by zone name instead
        of by value.
        """

        arbitrary_types_allowed = True
