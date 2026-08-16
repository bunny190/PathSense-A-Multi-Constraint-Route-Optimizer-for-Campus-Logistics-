# PathSense

**A multi-constraint route optimizer for campus logistics.**

PathSense answers a harder question than "what's the shortest path?" —
it answers *"what's the shortest path that's actually possible right now,
given what's closed, when things need to happen, and how much I can carry?"*

Built around a running theme of fest logistics (think: Saarang delivery
runs — gear drop-offs at venues, quads closed for stage builds, a handcart
with finite capacity), but the core is a general-purpose constrained
shortest-path library usable for any campus/warehouse/hostel-delivery graph.

## Features

- **Classic Dijkstra** — baseline shortest path (by time or distance).
- **A\*** — same guarantees as Dijkstra, faster convergence via a
  haversine-distance heuristic when nodes have lat/lon coordinates.
- **Constrained search** — a resource-constrained shortest-path (label-setting)
  solver that additionally enforces:
  - **Dynamic blocked nodes/edges** — closures active only during a time
    interval (e.g. a quad shut 20–50 minutes in), or permanent blocks.
  - **Time windows** — a node can only be serviced within `[earliest, latest]`;
    arriving early means waiting, arriving late means that branch is pruned.
  - **Capacity constraints** — a vehicle/runner carries a running load;
    pickups and deliveries at nodes must never push load below 0 or above
    the vehicle's capacity.

Infeasible branches are **pruned**, not penalized — the solver won't hand
you a "shortest path" that quietly violates a closure or blows past
capacity; it either finds a genuinely feasible route or reports why none
exists.

## Install

```bash
git clone <this-repo-url>
cd pathsense
pip install -e .
# or, for running the test suite too:
pip install -e ".[dev]"
```

No third-party runtime dependencies — pure standard library (`heapq`, `math`,
`dataclasses`).

## Quick start

```python
from pathsense import Graph, Node, Edge, dijkstra

g = Graph()
g.add_node(Node("STORE"))
g.add_node(Node("HOSTEL_B"))
g.add_edge(Edge("STORE", "HOSTEL_B", distance=500, base_time=8))

result = dijkstra(g, "STORE", "HOSTEL_B", mode="time")
print(result)
# STORE -> HOSTEL_B  | cost=8.0  arrival=8.0min  expanded=2
```

### Adding constraints

```python
from pathsense import Constraints, TimeWindow, BlockRule, constrained_search

constraints = Constraints(
    time_windows={"OAT": TimeWindow(earliest=0, latest=120)},
    block_rules=[BlockRule(node_or_source="QUAD", start=20, end=50)],
    demands={"STORE": 30, "OAT": -15, "HOSTEL_B": -15},
    vehicle_capacity=30,
)

result = constrained_search(g, "STORE", "HOSTEL_B", constraints, mode="time")
print(result)
```

### Run the full demo

```bash
python examples/saarang_demo.py
```

This walks through: unconstrained Dijkstra vs. A* on the same query
(same cost, A* expands fewer or equal nodes), a route that has to detour
around a mid-run venue closure, a full pickup-and-deliver run under a
capacity limit, and a deliberately infeasible case (capacity too small
for the initial pickup) to show how failures are reported.

## Project layout

```
pathsense/
├── pathsense/
│   ├── __init__.py       # public API
│   ├── graph.py          # Node, Edge, Graph
│   ├── constraints.py    # TimeWindow, BlockRule, Constraints
│   ├── algorithms.py     # dijkstra, astar, constrained_search, RouteResult
│   └── scenario.py       # Saarang-themed demo campus + constraints
├── examples/
│   └── saarang_demo.py
├── tests/
│   └── test_algorithms.py
├── pyproject.toml
├── requirements.txt
└── LICENSE
```

## How the constrained solver works

`constrained_search` is a **label-setting** search (a resource-extension
variant of Dijkstra, similar in spirit to time-dependent / resource-
constrained shortest path algorithms used in vehicle routing). Each label
tracks `(node, arrival_time, load, path, cost)`. When expanding a label
across an edge:

1. Check if the edge or the destination node is **blocked** at the
   resulting arrival time — if so, that branch is dropped.
2. Check the destination's **time window** — arriving too late drops the
   branch; arriving early just delays service (waiting is free but does
   consume time on the clock).
3. Apply the destination's **demand** to the running load and check it
   stays within `[0, vehicle_capacity]` — otherwise the branch is dropped.
4. Only labels that are strictly better (earlier service time, tie-broken
   by lower cost) than a previously seen label for the same
   `(node, load)` state are kept, keeping the search efficient.

The priority queue orders labels primarily by service time, so the first
time the goal is popped, that's the optimal feasible arrival — with the
path and total cost reconstructed from the label chain.

## Extending it

- **Multiple runners / fleet routing**: run `constrained_search` per
  runner with a shared "blocked" state that you update between calls
  (e.g. mark an edge as temporarily saturated once one cart has used it).
- **Weighted blend of time and distance**: add a `mode="blend"` to
  `Edge.weight()` in `graph.py` that returns `alpha * time + beta * distance`.
- **Real campus data**: swap `scenario.py` for a loader that reads nodes/
  edges from a CSV or GeoJSON export of actual paths — `Graph`/`Node`/`Edge`
  don't care where the data came from.

## Testing

```bash
pip install -e ".[dev]"
pytest tests/ -v
```

## License

MIT — see [LICENSE](LICENSE).
