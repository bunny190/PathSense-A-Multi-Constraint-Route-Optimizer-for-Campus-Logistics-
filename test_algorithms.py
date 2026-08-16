import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest

from pathsense import Graph, Node, Edge, TimeWindow, BlockRule, Constraints
from pathsense import dijkstra, astar, constrained_search
from pathsense.scenario import build_saarang_campus, build_saarang_constraints


# ------------------------------------------------------------------ #
# Fixtures
# ------------------------------------------------------------------ #
@pytest.fixture
def simple_graph() -> Graph:
    """A - B - C - D, plus a longer direct A-D edge, to give the solver a
    real choice between a short multi-hop path and a longer direct one."""
    g = Graph()
    for nid in "ABCD":
        g.add_node(Node(nid))
    g.add_edge(Edge("A", "B", distance=10, base_time=1))
    g.add_edge(Edge("B", "C", distance=10, base_time=1))
    g.add_edge(Edge("C", "D", distance=10, base_time=1))
    g.add_edge(Edge("A", "D", distance=100, base_time=100))
    return g


@pytest.fixture
def saarang_graph() -> Graph:
    return build_saarang_campus()


# ------------------------------------------------------------------ #
# Graph basics
# ------------------------------------------------------------------ #
def test_bidirectional_edges_create_reverse():
    g = Graph()
    g.add_node(Node("A"))
    g.add_node(Node("B"))
    g.add_edge(Edge("A", "B", distance=5, base_time=1))
    assert any(e.target == "B" for e in g.neighbors("A"))
    assert any(e.target == "A" for e in g.neighbors("B"))


def test_duplicate_node_raises():
    g = Graph()
    g.add_node(Node("A"))
    with pytest.raises(ValueError):
        g.add_node(Node("A"))


def test_edge_to_unknown_node_raises():
    g = Graph()
    g.add_node(Node("A"))
    with pytest.raises(ValueError):
        g.add_edge(Edge("A", "B", distance=1, base_time=1))


def test_haversine_distance_positive_for_distinct_coords():
    g = Graph()
    g.add_node(Node("A", lat=13.0, lon=80.2))
    g.add_node(Node("B", lat=13.01, lon=80.21))
    d = g.straight_line_distance("A", "B")
    assert d > 0
    assert g.straight_line_distance("A", "A") == pytest.approx(0.0, abs=1e-6)


def test_haversine_zero_when_coords_missing():
    g = Graph()
    g.add_node(Node("A"))
    g.add_node(Node("B"))
    assert g.straight_line_distance("A", "B") == 0.0


# ------------------------------------------------------------------ #
# Dijkstra
# ------------------------------------------------------------------ #
def test_dijkstra_finds_shortest_path(simple_graph):
    result = dijkstra(simple_graph, "A", "D", mode="time")
    assert result.found
    assert result.path == ["A", "B", "C", "D"]
    assert result.cost == pytest.approx(3.0)


def test_dijkstra_unreachable_goal():
    g = Graph()
    g.add_node(Node("A"))
    g.add_node(Node("B"))  # no edge between them
    result = dijkstra(g, "A", "B")
    assert not result.found


def test_dijkstra_unknown_start_or_goal(simple_graph):
    result = dijkstra(simple_graph, "A", "ZZZ")
    assert not result.found
    assert "not in graph" in result.reason


def test_dijkstra_same_start_and_goal(simple_graph):
    result = dijkstra(simple_graph, "A", "A")
    assert result.found
    assert result.path == ["A"]
    assert result.cost == 0.0


# ------------------------------------------------------------------ #
# A*
# ------------------------------------------------------------------ #
def test_astar_matches_dijkstra_cost(simple_graph):
    d = dijkstra(simple_graph, "A", "D", mode="time")
    a = astar(simple_graph, "A", "D", mode="time")
    assert a.found and d.found
    assert a.cost == pytest.approx(d.cost)
    assert a.path == d.path


def test_astar_expands_no_more_nodes_than_dijkstra_on_coord_graph(saarang_graph):
    d = dijkstra(saarang_graph, "STORE", "HOSTEL_B", mode="time")
    a = astar(saarang_graph, "STORE", "HOSTEL_B", mode="time")
    assert a.found and d.found
    assert a.cost == pytest.approx(d.cost)
    # A* with an admissible heuristic should never need to expand more
    # nodes than uninformed Dijkstra on the same graph/query.
    assert a.nodes_expanded <= d.nodes_expanded


# ------------------------------------------------------------------ #
# Constrained search — blocked nodes/edges
# ------------------------------------------------------------------ #
def test_permanent_block_forces_detour(simple_graph):
    # Block B entirely -> only route left is the long direct A-D edge.
    constraints = Constraints(block_rules=[BlockRule(node_or_source="B")])
    result = constrained_search(simple_graph, "A", "D", constraints)
    assert result.found
    assert result.path == ["A", "D"]


def test_temporary_block_allows_waiting_or_detour(saarang_graph):
    constraints = build_saarang_constraints()  # QUAD blocked t=20..50
    result = constrained_search(saarang_graph, "STORE", "OAT", constraints)
    assert result.found
    assert "QUAD" not in result.path  # should detour via STAGE_ROAD


def test_blocked_start_node_is_infeasible():
    g = Graph()
    g.add_node(Node("A"))
    g.add_node(Node("B"))
    g.add_edge(Edge("A", "B", distance=1, base_time=1))
    constraints = Constraints(block_rules=[BlockRule(node_or_source="A")])
    result = constrained_search(g, "A", "B", constraints)
    assert not result.found


# ------------------------------------------------------------------ #
# Constrained search — time windows
# ------------------------------------------------------------------ #
def test_time_window_missed_is_infeasible(simple_graph):
    # D can only be served before t=1, but the shortest path arrives at t=3.
    constraints = Constraints(time_windows={"D": TimeWindow(earliest=0, latest=1)})
    result = constrained_search(simple_graph, "A", "D", constraints)
    # The long direct A-D edge (cost 100) also arrives too late, so this
    # should be globally infeasible.
    assert not result.found


def test_time_window_causes_waiting(simple_graph):
    # B must not be serviced before t=5; arrival is t=1, so we should wait.
    constraints = Constraints(time_windows={"B": TimeWindow(earliest=5, latest=100)})
    result = constrained_search(simple_graph, "A", "C", constraints)
    assert result.found
    # service at B waits until t=5, then +1 to C => arrival 6
    assert result.arrival_time == pytest.approx(6.0)


# ------------------------------------------------------------------ #
# Constrained search — capacity
# ------------------------------------------------------------------ #
def test_capacity_violation_blocks_route(simple_graph):
    constraints = Constraints(
        demands={"A": 20, "D": -20},
        vehicle_capacity=10,  # too small for the pickup at A
    )
    result = constrained_search(simple_graph, "A", "D", constraints)
    assert not result.found
    assert "capacity" in result.reason


def test_capacity_respected_when_sufficient(simple_graph):
    constraints = Constraints(
        demands={"A": 5, "D": -5},
        vehicle_capacity=10,
    )
    result = constrained_search(simple_graph, "A", "D", constraints)
    assert result.found
    assert result.path == ["A", "B", "C", "D"]


def test_full_saarang_delivery_run_feasible(saarang_graph):
    constraints = build_saarang_constraints()
    result = constrained_search(saarang_graph, "STORE", "HOSTEL_B", constraints)
    assert result.found


def test_full_saarang_delivery_run_infeasible_with_tiny_capacity(saarang_graph):
    constraints = Constraints(
        demands={"STORE": 30, "HOSTEL_B": -15},
        vehicle_capacity=10,
    )
    result = constrained_search(saarang_graph, "STORE", "HOSTEL_B", constraints)
    assert not result.found
