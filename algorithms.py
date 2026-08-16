"""
algorithms.py — Route solvers for PathSense.

Three solvers are provided, in increasing order of sophistication:

  dijkstra(graph, start, goal, mode)
      Classic shortest path, no constraints. Baseline / sanity check.

  astar(graph, start, goal, mode)
      Dijkstra + straight-line-distance heuristic for faster convergence
      on graphs with node coordinates. Falls back to Dijkstra behavior
      when coordinates are absent (heuristic degrades to 0).

  constrained_search(graph, start, goal, constraints, mode)
      A label-setting shortest-path search (a constrained-shortest-path /
      resource-extension variant) that additionally enforces:
        - dynamic blocked nodes/edges (time-dependent)
        - per-node time windows (with waiting)
        - running vehicle capacity via pickup/delivery demands
      This is the one you actually want for real campus logistics runs,
      e.g. Saarang delivery routing where certain quads are closed during
      build-up hours and a runner can only carry so much gear at once.

All three return a `RouteResult` with the same shape so they're
interchangeable in calling code / a CLI / tests.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .constraints import Constraints
from .graph import Graph


@dataclass
class RouteResult:
    """Uniform result object returned by every solver in this module."""

    found: bool
    path: List[str] = field(default_factory=list)
    cost: float = float("inf")          # total weight per the chosen `mode`
    arrival_time: float = float("inf")  # minutes, meaningful for constrained_search
    nodes_expanded: int = 0
    reason: str = ""                    # human-readable note, esp. on failure

    def __str__(self) -> str:
        if not self.found:
            return f"No feasible route ({self.reason})"
        return (
            f"{' -> '.join(self.path)}  "
            f"| cost={self.cost:.1f}  arrival={self.arrival_time:.1f}min  "
            f"expanded={self.nodes_expanded}"
        )


# ---------------------------------------------------------------------- #
# Dijkstra
# ---------------------------------------------------------------------- #
def dijkstra(graph: Graph, start: str, goal: str, mode: str = "time") -> RouteResult:
    if not graph.has_node(start) or not graph.has_node(goal):
        return RouteResult(found=False, reason="start or goal not in graph")

    dist: Dict[str, float] = {start: 0.0}
    prev: Dict[str, str] = {}
    visited = set()
    pq: List[Tuple[float, str]] = [(0.0, start)]
    expanded = 0

    while pq:
        d, u = heapq.heappop(pq)
        if u in visited:
            continue
        visited.add(u)
        expanded += 1
        if u == goal:
            break
        for edge in graph.neighbors(u):
            v = edge.target
            nd = d + edge.weight(mode)
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))

    if goal not in dist:
        return RouteResult(found=False, nodes_expanded=expanded, reason="goal unreachable")

    return RouteResult(
        found=True,
        path=_reconstruct(prev, start, goal),
        cost=dist[goal],
        arrival_time=dist[goal] if mode == "time" else float("nan"),
        nodes_expanded=expanded,
    )


# ---------------------------------------------------------------------- #
# A*
# ---------------------------------------------------------------------- #
def astar(graph: Graph, start: str, goal: str, mode: str = "time") -> RouteResult:
    if not graph.has_node(start) or not graph.has_node(goal):
        return RouteResult(found=False, reason="start or goal not in graph")

    # Rough speed estimate (m/min) to convert straight-line distance into a
    # time heuristic when mode == "time"; kept conservative so it stays
    # admissible (never overestimates true remaining cost).
    assumed_speed_m_per_min = 80.0  # ~4.8 km/h brisk walking pace

    def h(node_id: str) -> float:
        d = graph.straight_line_distance(node_id, goal)
        if mode == "distance":
            return d
        return d / assumed_speed_m_per_min

    g_score: Dict[str, float] = {start: 0.0}
    prev: Dict[str, str] = {}
    visited = set()
    pq: List[Tuple[float, str]] = [(h(start), start)]
    expanded = 0

    while pq:
        _, u = heapq.heappop(pq)
        if u in visited:
            continue
        visited.add(u)
        expanded += 1
        if u == goal:
            break
        for edge in graph.neighbors(u):
            v = edge.target
            ng = g_score[u] + edge.weight(mode)
            if ng < g_score.get(v, float("inf")):
                g_score[v] = ng
                prev[v] = u
                heapq.heappush(pq, (ng + h(v), v))

    if goal not in g_score:
        return RouteResult(found=False, nodes_expanded=expanded, reason="goal unreachable")

    return RouteResult(
        found=True,
        path=_reconstruct(prev, start, goal),
        cost=g_score[goal],
        arrival_time=g_score[goal] if mode == "time" else float("nan"),
        nodes_expanded=expanded,
    )


# ---------------------------------------------------------------------- #
# Constrained search (time windows + capacity + dynamic blocks)
# ---------------------------------------------------------------------- #
@dataclass(order=True)
class _Label:
    """A search state: sort key is (time, distance-cost) for lexicographic
    priority — minimize arrival time first, tie-break on distance."""

    sort_key: Tuple[float, float]
    node: str = field(compare=False)
    time: float = field(compare=False)
    load: float = field(compare=False)
    path: Tuple[str, ...] = field(compare=False)
    cost: float = field(compare=False)


def constrained_search(
    graph: Graph,
    start: str,
    goal: str,
    constraints: Optional[Constraints] = None,
    mode: str = "time",
    start_time: float = 0.0,
) -> RouteResult:
    """Label-setting search honoring time windows, capacity, and dynamic
    blocked nodes/edges. This is a resource-constrained shortest path
    (RCSP) search: each label carries (arrival_time, load) alongside the
    usual distance/time cost, and a state is only expanded if it satisfies
    every active constraint at that arrival time.

    Infeasible branches (missed time window, blocked node/edge at that
    moment, capacity would be exceeded/negative) are pruned immediately
    rather than merely penalized, matching how a real logistics run
    would actually have to behave.
    """
    if constraints is None:
        constraints = Constraints()

    if not graph.has_node(start) or not graph.has_node(goal):
        return RouteResult(found=False, reason="start or goal not in graph")

    if constraints.is_node_blocked(start, start_time):
        return RouteResult(found=False, reason=f"start node {start!r} is blocked at t={start_time}")

    start_load = constraints.start_load + constraints.demand_for(start)
    if constraints.vehicle_capacity is not None and (
        start_load < 0 or start_load > constraints.vehicle_capacity
    ):
        return RouteResult(found=False, reason="start node demand violates capacity")

    start_window = constraints.window_for(start)
    if not start_window.feasible(start_time):
        return RouteResult(found=False, reason=f"start node {start!r} missed its time window")

    t0 = start_window.service_start(start_time)

    # best[(node, quantized_load)] = best (time, cost) seen, for pruning
    best: Dict[Tuple[str, float], Tuple[float, float]] = {}
    start_label = _Label(
        sort_key=(t0, 0.0), node=start, time=t0, load=start_load, path=(start,), cost=0.0
    )
    pq: List[_Label] = [start_label]
    expanded = 0
    best_failure_reason = "goal unreachable under given constraints"

    while pq:
        label = heapq.heappop(pq)
        key = (label.node, round(label.load, 6))
        seen = best.get(key)
        if seen and (label.time, label.cost) >= seen:
            continue
        best[key] = (label.time, label.cost)
        expanded += 1

        if label.node == goal:
            return RouteResult(
                found=True,
                path=list(label.path),
                cost=label.cost,
                arrival_time=label.time,
                nodes_expanded=expanded,
            )

        for edge in graph.neighbors(label.node):
            v = edge.target

            # Dynamic block check (edge and destination node), evaluated at
            # the moment we'd traverse it.
            if constraints.is_edge_blocked(label.node, v, label.time):
                best_failure_reason = f"edge {label.node}->{v} blocked en route"
                continue
            travel = edge.weight("time")  # travel time always advances the clock
            arrival = label.time + travel
            if constraints.is_node_blocked(v, arrival):
                best_failure_reason = f"node {v!r} blocked on arrival at t={arrival:.1f}"
                continue

            window = constraints.window_for(v)
            if not window.feasible(arrival):
                best_failure_reason = f"node {v!r} time window missed (arrived {arrival:.1f})"
                continue
            service_time = window.service_start(arrival)

            new_load = label.load + constraints.demand_for(v)
            if constraints.vehicle_capacity is not None and (
                new_load < 0 or new_load > constraints.vehicle_capacity
            ):
                best_failure_reason = f"capacity violated at {v!r} (load would be {new_load:.1f})"
                continue

            step_cost = edge.weight(mode)
            new_cost = label.cost + step_cost
            new_key = (v, round(new_load, 6))
            prior = best.get(new_key)
            if prior and (service_time, new_cost) >= prior:
                continue

            heapq.heappush(
                pq,
                _Label(
                    sort_key=(service_time, new_cost),
                    node=v,
                    time=service_time,
                    load=new_load,
                    path=label.path + (v,),
                    cost=new_cost,
                ),
            )

    return RouteResult(found=False, nodes_expanded=expanded, reason=best_failure_reason)


# ---------------------------------------------------------------------- #
# Helpers
# ---------------------------------------------------------------------- #
def _reconstruct(prev: Dict[str, str], start: str, goal: str) -> List[str]:
    path = [goal]
    while path[-1] != start:
        path.append(prev[path[-1]])
    path.reverse()
    return path
