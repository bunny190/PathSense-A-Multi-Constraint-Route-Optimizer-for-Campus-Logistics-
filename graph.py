"""
graph.py — Core graph data model for PathSense.

A campus is modeled as a directed weighted graph:
    Node  -> a physical location (hostel, venue, gate, junction...)
    Edge  -> a walkable/driveable path segment between two nodes

Edges carry both a `distance` (meters) and a `base_time` (minutes), since
route optimizers may want to minimize either, or a weighted blend of both.
Coordinates on nodes are optional but enable A*'s straight-line heuristic.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple


@dataclass
class Node:
    """A location in the campus graph."""

    id: str
    name: str = ""
    lat: Optional[float] = None
    lon: Optional[float] = None
    # Arbitrary tags, e.g. {"type": "hostel"} or {"type": "venue"}
    tags: Dict[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not self.name:
            self.name = self.id


@dataclass
class Edge:
    """A directed path segment from `source` to `target`."""

    source: str
    target: str
    distance: float  # meters
    base_time: float  # minutes, under normal (unblocked) conditions
    bidirectional: bool = True
    # capacity of this specific path segment, e.g. narrow gate/bridge
    # limiting how many units of cargo/people can pass per trip. None = unlimited.
    max_load: Optional[float] = None

    def weight(self, mode: str = "time") -> float:
        if mode == "distance":
            return self.distance
        if mode == "time":
            return self.base_time
        raise ValueError(f"Unknown weight mode: {mode!r}")


class Graph:
    """Directed weighted graph with adjacency-list storage."""

    def __init__(self) -> None:
        self._nodes: Dict[str, Node] = {}
        self._adj: Dict[str, List[Edge]] = {}

    # ------------------------------------------------------------------ #
    # Construction
    # ------------------------------------------------------------------ #
    def add_node(self, node: Node) -> None:
        if node.id in self._nodes:
            raise ValueError(f"Node {node.id!r} already exists")
        self._nodes[node.id] = node
        self._adj.setdefault(node.id, [])

    def add_edge(self, edge: Edge) -> None:
        for nid in (edge.source, edge.target):
            if nid not in self._nodes:
                raise ValueError(f"Edge references unknown node {nid!r}")
        self._adj.setdefault(edge.source, []).append(edge)
        if edge.bidirectional:
            reverse = Edge(
                source=edge.target,
                target=edge.source,
                distance=edge.distance,
                base_time=edge.base_time,
                bidirectional=False,  # avoid re-mirroring
                max_load=edge.max_load,
            )
            self._adj.setdefault(edge.target, []).append(reverse)

    # ------------------------------------------------------------------ #
    # Accessors
    # ------------------------------------------------------------------ #
    def node(self, node_id: str) -> Node:
        return self._nodes[node_id]

    def nodes(self) -> Iterable[Node]:
        return self._nodes.values()

    def neighbors(self, node_id: str) -> List[Edge]:
        return self._adj.get(node_id, [])

    def has_node(self, node_id: str) -> bool:
        return node_id in self._nodes

    def __len__(self) -> int:
        return len(self._nodes)

    # ------------------------------------------------------------------ #
    # Heuristic support
    # ------------------------------------------------------------------ #
    def straight_line_distance(self, a: str, b: str) -> float:
        """Haversine distance in meters. Returns 0 if coordinates are missing
        (which keeps A* admissible but degrades it to Dijkstra)."""
        na, nb = self._nodes[a], self._nodes[b]
        if None in (na.lat, na.lon, nb.lat, nb.lon):
            return 0.0
        r = 6_371_000.0  # Earth radius, meters
        lat1, lon1, lat2, lon2 = map(math.radians, (na.lat, na.lon, nb.lat, nb.lon))
        dlat, dlon = lat2 - lat1, lon2 - lon1
        h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
        return 2 * r * math.asin(math.sqrt(h))
