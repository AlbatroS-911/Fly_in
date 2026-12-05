from pydantic import BaseModel, Field

from .model_node import Node


class Drone(BaseModel):
    """ A single drone moving through the zone network.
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

        arbitrary_types_allowed = True
