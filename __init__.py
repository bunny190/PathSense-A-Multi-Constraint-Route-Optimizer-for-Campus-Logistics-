"""
PathSense — Multi-Constraint Route Optimizer for Campus Logistics.

Public API:
    Graph, Node, Edge          -> graph model
    TimeWindow, BlockRule       -> constraint primitives
    dijkstra, astar             -> classic shortest-path solvers
    constrained_search          -> time-window + capacity + blocked-node aware solver
    RouteResult                 -> result object returned by all solvers
"""

from .graph import Graph, Node, Edge
from .constraints import TimeWindow, BlockRule, Constraints
from .algorithms import dijkstra, astar, constrained_search, RouteResult

__all__ = [
    "Graph",
    "Node",
    "Edge",
    "TimeWindow",
    "BlockRule",
    "Constraints",
    "dijkstra",
    "astar",
    "constrained_search",
    "RouteResult",
]

__version__ = "0.1.0"
