"""Contain the Node class to instanciate a node model."""

from enum import Enum

from pydantic import BaseModel, Field


class NodeType(Enum):
    """The four zone behaviors allowed by the map format.

    Each member's value is the exact lowercase string used in a map
    file's ``zone=`` metadata tag, so ``NodeType(zone_str)`` can parse
    it directly and raise ``ValueError`` on anything else.

    Attributes:
        NORMAL: Default type. Costs 1 turn to enter.
        PRIORITY: Costs 1 turn to enter, like NORMAL, but the solver's
            search prefers paths that cross more priority zones when
            several paths tie on turn count.
        BLOCKED: Impassable. No drone may ever enter or pass through
            it; it is skipped entirely by both the reachability check
            and the pathfinding search.
        RESTRICTED: Costs 2 turns to enter. A drone that starts moving
            into a restricted zone is committed: it occupies the
            connection for both turns and cannot wait mid-transit.
    """

    NORMAL = "normal"
    PRIORITY = "priority"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"


class Node(BaseModel):
    """A single zone (waypoint) on the simulation map.

    A Node is built once by :class:`MapParser` from one ``hub:``,
    ``start_hub:`` or ``end_hub:`` line and then shared by reference:
    the same instance is referenced by every :class:`Connection` that
    touches it and by every :class:`Drone` currently located there.
    Pydantic validates every field on construction, so an invalid
    value (for example a non-positive ``max_drones``) raises a
    ``pydantic.ValidationError`` before an instance ever exists.

    Attributes:
        name: The zone's unique identifier, as written in the map
            file. Never contains a dash, since dashes separate the
            two endpoints of a ``connection:`` line.
        x: Integer x coordinate, used only for layout.
        y: Integer y coordinate, used only for layout.
        node_type: The zone's :class:`NodeType`. Supplied under the
            map file's ``zone=`` key, which is why the field's
            Pydantic alias is ``"zone"`` rather than ``"node_type"``.
        max_drones: How many drones may occupy this zone during the
            same turn. Defaults to 1. The subject's start/end
            exemption is enforced by the simulation engine, not here,
            so this field is simply ignored by the engine for the
            start and end hubs.
        color: A free-form single-word label from the map file's
            ``color=`` key, used only for display.
            Defaults to ``"none"``.
    """

    name: str
    node_x: int
    node_y: int
    node_type: NodeType = Field(default=NodeType.NORMAL, alias="zone")
    max_drones: int = Field(default=1, ge=1)
    color: str = "none"

    @property
    def cost(self) -> int:
        """Return how many simulation turns it takes to enter this zone.

        This is the edge weight used throughout the solver: it is
        added to a drone's turn counter whenever it moves into this
        zone, and it determines how many consecutive path entries
        (one, or two for restricted zones) a single move produces.

        Returns:
            int: ``2`` if this zone is :attr:`NodeType.RESTRICTED`,
            otherwise ``1`` (covers normal, priority; blocked zones
            are never entered, so their cost is never queried).
        """
        return 2 if self.node_type == NodeType.RESTRICTED else 1

    class Config:
        """Pydantic configuration.

        ``populate_by_name = True`` lets callers construct a Node
        with either the field name (``node_type=...``) or its alias
        (``zone=...``); the parser always uses the alias to mirror
        the map file's own vocabulary.
        """

        populate_by_name = True
