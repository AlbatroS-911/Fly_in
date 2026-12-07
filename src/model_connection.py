"""Contain teh class to instanciate a connection between two zones."""

from pydantic import BaseModel, Field

from .model_node import Node


class ConnectionNode(BaseModel):
    """A bidirectional link between two zones.

    A Connection is built once per ``connection:`` line by
    :class:`MapParser` and is undirected in every sense that matters
    to the simulation: :attr:`name` and :attr:`uid` both normalize
    the pair of endpoint names so that ``a-b`` and ``b-a`` are always
    treated as the exact same connection, including for duplicate
    detection and for capacity bookkeeping (drones traveling in
    either direction share the same ``max_link_capacity``).

    Attributes:
        node_a: One endpoint of the connection.
        node_b: The other endpoint of the connection.
        max_link_capacity: How many drones may traverse this
            connection during the same turn, in either direction
            combined. A restricted-zone transit occupies this
            capacity for both of its turns. Defaults to 1.
    """

    node_a: Node
    node_b: Node
    max_capacity: int = Field(default=1, ge=1)

    @property
    def connection_sens(self) -> frozenset[str]:
        """Return an order-independent identifier for this connection.

        Used by the parser to detect a duplicate ``connection:`` line
        regardless of which endpoint is written first, since a
        ``frozenset`` of the two names compares equal no matter the
        order they were given in.

        Returns:
            frozenset[str]: The set ``{node_a.name, node_b.name}``.
        """
        return frozenset([self.node_a.name, self.node_b.name])

    @property
    def connection_name(self) -> str:
        """Return the connection's canonical, sorted display name.

        This is the exact string the simulation log uses for a drone
        in flight toward a restricted zone (``D<ID>-<name>``), and it
        is also the key used in the solver's ``link_reservations``
        table, so both must agree on endpoint order regardless of how
        the connection was written in the map file.

        Returns:
            str: The two endpoint names joined by a dash, with the
            alphabetically smaller name first, for example
            ``"hub-roof1"``.
        """
        names = sorted([self.node_a.name, self.node_b.name])
        return f"{names[0]}-{names[1]}"

    def get_destination(self, origin_name: str) -> Node:
        """Return the zone at the far end of this connection.

        Args:
            origin_name: The name of the zone a drone is departing
                from. Expected to match either :attr:`node_a` or
                :attr:`node_b`; if it matches neither, ``node_a`` is
                returned as a harmless fallback rather than raising.

        Returns:
            Node: ``node_b`` if ``origin_name`` is ``node_a``'s name,
            otherwise ``node_a``.
        """
        if self.node_a.name == origin_name:
            return self.node_b
        return self.node_a

    class Config:
        """Pydantic configuration.

        ``arbitrary_types_allowed = True`` is required because
        ``node_a`` and ``node_b`` are nested Pydantic models
        (:class:`Node`) referenced by identity.
        """

        arbitrary_types_allowed = True
