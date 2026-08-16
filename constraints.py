"""
constraints.py — Dynamic constraint primitives for PathSense.

Three constraint families are supported, matching real campus-logistics
situations (e.g. running deliveries during Saarang):

1. TimeWindow    — a node may only be *visited/served* within [earliest, latest]
                   (minutes from the start of planning). Arriving early means
                   waiting; arriving late means the node is infeasible on this path.
2. BlockRule     — a node or edge is impassable during a given time interval
                   (e.g. a quad closed for a stage build, a gate shut for
                   VIP movement) or blocked permanently.
3. Capacity      — the vehicle/runner carries a finite load; each node has a
                   demand (positive = pickup, negative = drop-off/delivered),
                   and the route must never exceed `vehicle_capacity`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional


@dataclass
class TimeWindow:
    """Feasible service window for a node, in minutes from t=0."""

    earliest: float = 0.0
    latest: float = float("inf")

    def feasible(self, arrival_time: float) -> bool:
        return arrival_time <= self.latest

    def service_start(self, arrival_time: float) -> float:
        """Time service actually begins — waiting if we arrive early."""
        return max(arrival_time, self.earliest)


@dataclass
class BlockRule:
    """A node or edge (source, target) blocked during [start, end).

    Set target=None to block a whole node. Set start/end to None for a
    permanent block. Times are minutes from t=0, matching TimeWindow.
    """

    node_or_source: str
    target: Optional[str] = None
    start: Optional[float] = None
    end: Optional[float] = None

    def blocks_node(self, node_id: str, t: float) -> bool:
        if self.target is not None:
            return False
        if self.node_or_source != node_id:
            return False
        return self._active(t)

    def blocks_edge(self, source: str, target: str, t: float) -> bool:
        if self.target is None:
            return False
        if (self.node_or_source, self.target) != (source, target):
            return False
        return self._active(t)

    def _active(self, t: float) -> bool:
        if self.start is None and self.end is None:
            return True  # permanent
        lo = self.start if self.start is not None else float("-inf")
        hi = self.end if self.end is not None else float("inf")
        return lo <= t < hi


@dataclass
class Constraints:
    """Bundle of all constraints applied during a search."""

    time_windows: Dict[str, TimeWindow] = field(default_factory=dict)
    block_rules: list = field(default_factory=list)
    demands: Dict[str, float] = field(default_factory=dict)  # node_id -> load delta
    vehicle_capacity: Optional[float] = None
    start_load: float = 0.0

    # -- queries used by the solver -----------------------------------
    def is_node_blocked(self, node_id: str, t: float) -> bool:
        return any(r.blocks_node(node_id, t) for r in self.block_rules)

    def is_edge_blocked(self, source: str, target: str, t: float) -> bool:
        return any(r.blocks_edge(source, target, t) for r in self.block_rules)

    def window_for(self, node_id: str) -> TimeWindow:
        return self.time_windows.get(node_id, TimeWindow())

    def demand_for(self, node_id: str) -> float:
        return self.demands.get(node_id, 0.0)
