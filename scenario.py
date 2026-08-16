"""
scenario.py — A Saarang-flavored demo campus for PathSense.

Models a small slice of an IIT-Madras-style campus during a fest: hostels,
a supply store, venues, and a couple of narrow/gate-like connectors. Useful
as a runnable example and as fixtures for tests.

Coordinates are illustrative offsets (small lat/lon deltas), not real
survey data — enough to make A*'s heuristic meaningfully different from
Dijkstra's uninformed search.
"""

from __future__ import annotations

from .constraints import BlockRule, Constraints, TimeWindow
from .graph import Edge, Graph, Node


def build_saarang_campus() -> Graph:
    g = Graph()

    nodes = [
        Node("STORE", "Central Supplies Store", 12.9900, 80.2330, {"type": "store"}),
        Node("GATE1", "Main Gate", 12.9910, 80.2320, {"type": "gate"}),
        Node("HOSTEL_A", "Hostel A (Green)", 12.9925, 80.2300, {"type": "hostel"}),
        Node("HOSTEL_B", "Hostel B (Alakananda)", 12.9935, 80.2280, {"type": "hostel"}),
        Node("QUAD", "Central Quad", 12.9918, 80.2305, {"type": "venue"}),
        Node("OAT", "Open Air Theatre (OAT)", 12.9905, 80.2295, {"type": "venue"}),
        Node("STAGE_ROAD", "Stage Access Road", 12.9912, 80.2298, {"type": "junction"}),
        Node("FOOD_COURT", "Food Court", 12.9928, 80.2312, {"type": "venue"}),
    ]
    for n in nodes:
        g.add_node(n)

    edges = [
        Edge("STORE", "GATE1", distance=150, base_time=2),
        Edge("GATE1", "STAGE_ROAD", distance=300, base_time=4),
        Edge("STAGE_ROAD", "OAT", distance=200, base_time=3, max_load=40),  # narrow backstage path
        Edge("STAGE_ROAD", "QUAD", distance=350, base_time=5),
        Edge("QUAD", "HOSTEL_A", distance=400, base_time=6),
        Edge("QUAD", "FOOD_COURT", distance=250, base_time=3),
        Edge("HOSTEL_A", "HOSTEL_B", distance=450, base_time=7),
        Edge("FOOD_COURT", "HOSTEL_B", distance=500, base_time=8),
        Edge("GATE1", "QUAD", distance=500, base_time=7),  # alternate, longer route
    ]
    for e in edges:
        g.add_edge(e)

    return g


def build_saarang_constraints() -> Constraints:
    """A representative delivery-day scenario:

    - The OAT is only accessible 09:00-11:00 relative to t=0 (minutes),
      because the runner needs to drop sound equipment before rehearsal.
    - The Central Quad is *blocked* from minute 20 to 50 for a stage build.
    - A gear-delivery run: pick up 30 units of load at STORE, drop 15 at
      OAT and 15 at HOSTEL_B, with a vehicle/handcart capacity of 30.
    """
    constraints = Constraints(
        time_windows={
            "OAT": TimeWindow(earliest=0, latest=120),
        },
        block_rules=[
            BlockRule(node_or_source="QUAD", start=20, end=50),
        ],
        demands={
            "STORE": 30,     # pickup
            "OAT": -15,      # delivery
            "HOSTEL_B": -15,  # delivery
        },
        vehicle_capacity=30,
    )
    return constraints
