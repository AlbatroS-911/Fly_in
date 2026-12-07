"""Contain the Parsing class to extract all the data from map file."""

import re

from pydantic import ValidationError

from typing import Callable, Dict, List, Optional, Set, Tuple
from .model_connection import ConnectionNode
from .model_node import Node, NodeType

NODE_PATTERN = re.compile(r"(\S+)\s+(-?\d+)\s+(-?\d+)(?:\s+\[([^\]]*)\])?")
CONNECTION_PATTERN = re.compile(r"([^\s-]+)-([^\s-]+)(?:\s+\[([^\]]*)\])?")
NODE_PREFIXES = ("hub", "start_hub", "end_hub")
NODE_KEYS: Set[str] = {"zone", "color", "max_drones"}
CONNECTIONS_KEYS: Set[str] = {"max_link_capacity"}


class Parsing:
    """Reads a map file and builds its zone/connection graph.

    Usage is always the same two steps: construct a ``MapParser``,
    then call :meth:`parse` with a file path. After a successful
    call, :attr:`nodes`, :attr:`connections`, :attr:`nb_drones`,
    :attr:`start_node` and :attr:`end_node` are fully populated and
    ready to hand to ``SwarmSolver`` and ``SimulationEngine``. If
    :meth:`parse` raises, the parser's state should be treated as
    unusable and discarded.

    Attributes:
        nodes: Every zone parsed so far, keyed by its unique name.
        connections: Every connection parsed so far, in file order.
        nb_drones: The drone count declared by the ``nb_drones:``
            line, or 0 if that line has not been seen yet.
        start_node: The zone declared with ``start_hub:``, or
            ``None`` until that line has been parsed.
        end_node: The zone declared with ``end_hub:``, or ``None``
            until that line has been parsed.
    """

    def __init__(self) -> None:
        """Initialize an empty parser with no graph data yet.

        All attributes start at their "nothing parsed" value; they
        are only ever populated by :meth:`parse`.
        """
        self.nodes: Dict[str, Node] = {}
        self.connections: List[ConnectionNode] = []
        self.nb_drones: int = 0
        self.start_node: Optional[Node] = None
        self.end_node: Optional[Node] = None
        self._nb_drones_defined: bool = False
        self._connection_names: Set[str] = set()

    @staticmethod
    def _to_int(value: str, field: str) -> int:
        try:
            return int(value)
        except ValueError:
            raise ValueError(
                f"{field} must be an integer (got '{value}')"
            ) from None

    @staticmethod
    def _pydantic_message(error: ValidationError) -> str:
        return "; ".join(
            f"{'.'.join(str(p) for p in e['loc'])}: {e['msg']}"
            for e in error.errors()
        )

    def _metadata_parse(self, metadata_str: Optional[str], allowed: Set[str]
                        ) -> Dict[str, str]:
        """Parse a metadata block made of space-separated ``key=value`` pairs.

        Args:
            metadata_str: The text between the brackets, or None if absent.
            allowed: The keys accepted in this kind of block.

        Returns:
            Dict[str, str]: The parsed pairs.

        Raises:
            ValueError: On a token that is not ``key=value``, an empty key or
                value, an unknown key, or a duplicated key.
        """
        result: Dict[str, str] = {}
        if not metadata_str:
            return result
        for token in metadata_str.split():
            key, sep, value = token.partition("=")
            if not sep or not key or not value or "=" in value:
                raise ValueError(
                    f"invalid metadata '{token}', expected key=value"
                )
            if key not in allowed:
                raise ValueError(
                    f"unknown metadata key '{key}' "
                    f"(allowed: {', '.join(sorted(allowed))})"
                )
            if key in result:
                raise ValueError(f"duplicate metadata key '{key}'")
            result[key] = value
        return result

    def _nb_drones_parse(self, value: str) -> None:
        """Parse the nb_drones section and add this to the attributes."""
        if self._nb_drones_defined:
            raise ValueError("nb_drones is defined more than once")
        number = self._to_int(value, "nb_drones")
        if number <= 0:
            raise ValueError(
                f"nb_drones must be a positive integer (got {number})"
            )
        self.nb_drones = number
        self._nb_drones_defined = True

    def _node_parse(self, prefix: str, rest: str) -> None:
        """Match the ``<name> <x> <y> [<metadata>]`` format."""
        match = NODE_PATTERN.fullmatch(rest)
        if not match:
            raise ValueError(
                "invalid zone, expected '<name> <x> <y> [metadata]'"
            )
        name, x_str, y_str, metadata_str = match.groups()
        if "-" in name:
            raise ValueError(f"dashes are forbidden in zone name '{name}'")
        if name in self.nodes:
            raise ValueError(f"duplicate zone '{name}'")
        if prefix == "start_hub" and self.start_node:
            raise ValueError("multiple start_hub detected")
        if prefix == "end_hub" and self.end_node:
            raise ValueError("multiple end_hub detected")

        meta = self._metadata_parse(metadata_str, NODE_KEYS)
        zone_str = meta.get("zone", "normal")
        try:
            zone_type = NodeType(zone_str)
        except ValueError:
            raise ValueError(f"invalid zone type '{zone_str}'") from None

        node = Node(
            name=name,
            node_x=int(x_str),
            node_y=int(y_str),
            zone=zone_type,
            max_drones=self._to_int(meta.get("max_drones", "1"), "max_drones"),
            color=meta.get("color", "none")
        )
        self.nodes[name] = node
        if prefix == "start_hub":
            self.start_node = node
        elif prefix == "end_hub":
            self.end_node = node

    def _declaration_parse(self, line: str) -> None:
        """Handle nb_drones and every kind of hub line."""
        if ":" not in line:
            raise ValueError(f"unrecognized line '{line}'")
        prefix, rest = line.split(":", 1)
        prefix, rest = prefix.strip(), rest.strip()
        if prefix == "nb_drones":
            self._nb_drones_parse(rest)
        elif prefix in NODE_PREFIXES:
            self._node_parse(prefix, rest)
        else:
            raise ValueError(f"unknown directive '{prefix}'")

    def _connection_parse(self, line: str) -> None:
        """Must match ``<name1>-<name2> [<metadata>]`` format."""
        _, rest = line.split(":", 1)
        match = CONNECTION_PATTERN.fullmatch(rest.strip())
        if not match:
            raise ValueError(
                "invalid connection, expected '<zone1>-<zone2> [metadata]'"
            )
        name_a, name_b, metadata_str = match.groups()
        if name_a == name_b:
            raise ValueError(f"zone '{name_a}' cannot connect to itself")
        for name in (name_a, name_b):
            if name not in self.nodes:
                raise ValueError(f"connection uses unknown zone '{name}'")

        meta = self._metadata_parse(metadata_str, CONNECTIONS_KEYS)
        connection = ConnectionNode(
            node_a=self.nodes[name_a],
            node_b=self.nodes[name_b],
            max_capacity=self._to_int(
                meta.get("max_link_capacity", "1"), "max_link_capacity"
            )
        )
        if connection.connection_name in self._connection_names:
            raise ValueError(
                f"duplicate connection '{connection.connection_name}'"
            )
        self._connection_names.add(connection.connection_name)
        self.connections.append(connection)

    def _validation_system(self) -> None:
        """Global checks, run after declarations and before connections."""
        if not self._nb_drones_defined:
            raise ValueError("Parsing Error: map must define nb_drones")
        if self.start_node is None:
            raise ValueError("Parsing Error: map must have a start_hub")
        if self.end_node is None:
            raise ValueError("Parsing Error: map must have an end_hub")

    def _read_lines(self, file_path: str) -> List[Tuple[int, str]]:
        try:
            with open(file_path, "r") as file:
                raw_lines = file.readlines()
        except FileNotFoundError:
            raise FileNotFoundError(
                f"Map file not found '{file_path}'"
            ) from None
        except OSError as e:
            raise ValueError(
                f"Parsing Error: cannot read '{file_path}': {e}"
            ) from e
        return [
            (number, clean)
            for number, raw in enumerate(raw_lines, 1)
            if (clean := raw.split("#")[0].strip())
        ]

    def _run_phase(
        self,
        lines: List[Tuple[int, str]],
        handler: Callable[[str], None]
    ) -> None:
        for line_number, line in lines:
            try:
                handler(line)
            except ValidationError as e:
                raise ValueError(
                    f"Parsing Error (Line {line_number}): "
                    f"{self._pydantic_message(e)}"
                ) from e
            except ValueError as e:
                raise ValueError(
                    f"Parsing Error (Line {line_number}): {e}"
                ) from e

    def parse(self, file_path: str) -> None:
        """Parse a map file and populate this parser's graph attributes.

        Reads the file line by line using a context manager (so the
        handle is always closed, even on error). Each line has any
        ``#`` comment stripped and is skipped entirely if it becomes
        empty; otherwise it is dispatched to :meth:`_process_line`.
        Any exception raised while handling a line (either a Pydantic
        ``ValidationError`` from an invalid Node/Connection field, or
        any other ``Exception`` from the line's own parsing logic) is
        caught and re-raised as a single ``ValueError`` that names the
        offending line number, so the caller never has to inspect a
        raw traceback to find the cause. Once every line has been
        read without error, :meth:`_validate_structure` performs the
        remaining whole-file checks (a start hub, an end hub, and a
        positive drone count must all be present).

        Args:
            file_path: Path to the map file to read.

        Raises:
            FileNotFoundError: If ``file_path`` does not exist.
            ValueError: If any line is malformed, any field fails
                Pydantic validation, or the whole-file structural
                checks in :meth:`_validate_structure` fail. The
                message always includes the line number when the
                error originates from a specific line.
        """
        lines: List[Tuple[int, str]] = self._read_lines(file_path)
        declarations: List[Tuple[int, str]] = [
            item for item in lines if not item[1].startswith("connection:")
        ]
        connections: List[Tuple[int, str]] = [
            item for item in lines if item[1].startswith("connection:")
        ]

        self._run_phase(declarations, self._declaration_parse)
        self._validation_system()
        self._run_phase(connections, self._connection_parse)
