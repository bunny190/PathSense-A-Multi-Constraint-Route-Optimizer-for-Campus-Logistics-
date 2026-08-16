"""
Run me with:  python examples/saarang_demo.py

Demonstrates PathSense on a small Saarang-fest campus:
  1. Plain Dijkstra (fastest route, no constraints)
  2. A* (same result, fewer nodes expanded — informed search)
  3. Constrained search — same graph, but with the Central Quad closed
     for a stage build between t=20 and t=50, the OAT only servable in a
     time window, and a capacity-limited gear delivery (pickup at STORE,
     drop-offs at OAT and HOSTEL_B).
"""

from pathsense import dijkstra, astar, constrained_search
from pathsense.scenario import build_saarang_campus, build_saarang_constraints


def main() -> None:
    graph = build_saarang_campus()

    print("=== Dijkstra: STORE -> HOSTEL_B (unconstrained) ===")
    print(dijkstra(graph, "STORE", "HOSTEL_B", mode="time"))

    print("\n=== A*: STORE -> HOSTEL_B (unconstrained) ===")
    print(astar(graph, "STORE", "HOSTEL_B", mode="time"))

    print("\n=== Constrained: STORE -> OAT (Quad closed t=20-50, OAT window) ===")
    constraints = build_saarang_constraints()
    result = constrained_search(graph, "STORE", "OAT", constraints, mode="time")
    print(result)
    print(
        "Note: with the Quad blocked mid-run, the solver should route around it "
        "via STAGE_ROAD rather than failing outright."
    )

    print("\n=== Constrained: STORE -> HOSTEL_B, full delivery run ===")
    result2 = constrained_search(graph, "STORE", "HOSTEL_B", constraints, mode="time")
    print(result2)

    print("\n=== Infeasible example: capacity too small for the pickup ===")
    from pathsense.constraints import Constraints, TimeWindow, BlockRule

    tight = Constraints(
        demands={"STORE": 30, "HOSTEL_B": -15},
        vehicle_capacity=10,  # too small for a 30-unit pickup at STORE
    )
    print(constrained_search(graph, "STORE", "HOSTEL_B", tight, mode="time"))


if __name__ == "__main__":
    main()
