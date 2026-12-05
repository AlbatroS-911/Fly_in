from pydantic import BaseModel, Field

from .model_node import Node


class ConnectionNode(BaseModel):
    node_a: Node
    node_b: Node
    max_capacity: int = Field(default=1, ge=1)

    @property
    def connection_sens(self) -> frozenset[str]:
        return frozenset([self.node_a.name, self.node_b.name])

    @property
    def connection_name(self) -> str:
        names = sorted([self.node_a.name, self.node_b.name])
        return f"{names[0]}-{names[1]}"

    def get_destination(self, origin_name: str) -> Node:
        if self.node_a.name == origin_name:
            return self.node_b
        return self.node_a

    class Config:
        arbitrary_types_allowed = True
