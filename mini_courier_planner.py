"""
Mini-Courier Planner
Design & Analysis of Algorithms (ETCCDA302)

Algorithms:
1. Merge Sort: prioritizes parcels by deadline, then priority.
2. 0/1 Knapsack (Dynamic Programming): selects the best parcel set under
   the vehicle's weight capacity.
3. Dijkstra: computes shortest paths between delivery locations.
4. Nearest Neighbour TSP approximation: constructs a practical delivery tour.
5. Benchmarking: records runtime as input size increases.

Run:
    python mini_courier_planner.py
    python mini_courier_planner.py --benchmark
"""
from __future__ import annotations
import argparse
import csv
import heapq
import json
import random
import time
from pathlib import Path
from typing import Dict, List, Tuple, Optional

ROOT = Path(__file__).resolve().parent
DATA_FILE = ROOT / "data" / "parcels.json"
GRAPH_FILE = ROOT / "data" / "road_network.json"
RESULTS_DIR = ROOT / "results"


def merge_sort_parcels(parcels: List[dict]) -> List[dict]:
    """Stable merge sort: earlier deadline first, then higher priority."""
    if len(parcels) <= 1:
        return parcels[:]
    mid = len(parcels) // 2
    left = merge_sort_parcels(parcels[:mid])
    right = merge_sort_parcels(parcels[mid:])
    merged, i, j = [], 0, 0
    key = lambda p: (p["deadline"], -p["priority"], p["id"])
    while i < len(left) and j < len(right):
        if key(left[i]) <= key(right[j]):
            merged.append(left[i]); i += 1
        else:
            merged.append(right[j]); j += 1
    merged.extend(left[i:])
    merged.extend(right[j:])
    return merged


def knapsack_select(parcels: List[dict], capacity: int) -> Tuple[List[dict], int, List[List[int]]]:
    """
    0/1 Knapsack using a 2D DP table.
    Parcel weight is in kg (integer); value is its business priority score.
    Returns selected parcels, maximum value and DP table.
    """
    if capacity < 0:
        raise ValueError("Capacity cannot be negative.")
    n = len(parcels)
    dp = [[0] * (capacity + 1) for _ in range(n + 1)]
    for i in range(1, n + 1):
        weight = int(parcels[i - 1]["weight"])
        value = int(parcels[i - 1]["value"])
        for w in range(capacity + 1):
            dp[i][w] = dp[i - 1][w]
            if weight <= w:
                dp[i][w] = max(dp[i][w], value + dp[i - 1][w - weight])

    selected = []
    w = capacity
    for i in range(n, 0, -1):
        if dp[i][w] != dp[i - 1][w]:
            parcel = parcels[i - 1]
            selected.append(parcel)
            w -= int(parcel["weight"])
    selected.reverse()
    return selected, dp[n][capacity], dp


def dijkstra(graph: Dict[str, Dict[str, int]], source: str):
    """Single-source shortest paths for a non-negative weighted graph."""
    if source not in graph:
        raise ValueError(f"Unknown source location: {source}")
    distances = {node: float("inf") for node in graph}
    previous: Dict[str, Optional[str]] = {node: None for node in graph}
    distances[source] = 0
    heap = [(0, source)]
    while heap:
        current_distance, node = heapq.heappop(heap)
        if current_distance != distances[node]:
            continue
        for neighbour, weight in graph[node].items():
            if weight < 0:
                raise ValueError("Dijkstra requires non-negative edge weights.")
            candidate = current_distance + weight
            if candidate < distances[neighbour]:
                distances[neighbour] = candidate
                previous[neighbour] = node
                heapq.heappush(heap, (candidate, neighbour))
    return distances, previous


def reconstruct_path(previous: dict, target: str) -> List[str]:
    path = []
    node = target
    while node is not None:
        path.append(node)
        node = previous[node]
    return list(reversed(path))


def all_pairs_shortest_paths(graph: dict):
    distances, paths = {}, {}
    for source in graph:
        dist, prev = dijkstra(graph, source)
        distances[source] = dist
        paths[source] = {target: reconstruct_path(prev, target)
                         for target in graph if dist[target] != float("inf")}
    return distances, paths


def nearest_neighbour_tour(depot: str, destinations: List[str], distances: dict):
    """Nearest-neighbour TSP heuristic over shortest-path distances."""
    remaining = set(destinations)
    remaining.discard(depot)
    current = depot
    order = [depot]
    total = 0
    while remaining:
        next_node = min(remaining, key=lambda node: (distances[current][node], node))
        leg = distances[current][next_node]
        if leg == float("inf"):
            raise ValueError(f"No route from {current} to {next_node}.")
        total += leg
        current = next_node
        order.append(current)
        remaining.remove(current)
    if current != depot:
        return_leg = distances[current][depot]
        if return_leg == float("inf"):
            raise ValueError(f"No return route from {current} to depot {depot}.")
        total += return_leg
        order.append(depot)
    return order, total


def load_inputs():
    with DATA_FILE.open(encoding="utf-8") as f:
        parcels = json.load(f)
    with GRAPH_FILE.open(encoding="utf-8") as f:
        graph = json.load(f)
    return parcels, graph


def run_planner(capacity: int = 15, depot: str = "Depot", verbose: bool = True):
    parcels, graph = load_inputs()
    sorted_parcels = merge_sort_parcels(parcels)
    selected, best_value, dp = knapsack_select(sorted_parcels, capacity)
    distances, paths = all_pairs_shortest_paths(graph)

    # The depot is included in the graph. Destinations are those of selected parcels.
    destinations = sorted({p["destination"] for p in selected})
    unknown = [d for d in destinations if d not in graph]
    if unknown:
        raise ValueError(f"Destinations missing from road network: {unknown}")
    route, route_distance = nearest_neighbour_tour(depot, destinations, distances)

    result = {
        "vehicle_capacity_kg": capacity,
        "sorted_parcels": sorted_parcels,
        "selected_parcels": selected,
        "total_selected_weight_kg": sum(p["weight"] for p in selected),
        "knapsack_total_value": best_value,
        "delivery_route": route,
        "route_distance_km": route_distance,
        "route_legs": [
            {"from": a, "to": b, "distance_km": distances[a][b],
             "shortest_path": paths[a][b]}
            for a, b in zip(route, route[1:])
        ],
        "dp_table": dp,
    }
    RESULTS_DIR.mkdir(exist_ok=True)
    with (RESULTS_DIR / "latest_result.json").open("w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    if verbose:
        print_report(result)
    return result


def print_report(result: dict):
    print("\n" + "=" * 66)
    print("             MINI-COURIER PLANNER - EXECUTION REPORT")
    print("=" * 66)
    print(f"Vehicle capacity : {result['vehicle_capacity_kg']} kg")
    print("\n1) PARCEL PRIORITIZATION (Merge Sort)")
    for p in result["sorted_parcels"]:
        print(f"  {p['id']:>4} | deadline {p['deadline']:>2} | "
              f"priority {p['priority']} | {p['weight']} kg | {p['destination']}")
    print("\n2) OPTIMAL PACKING (0/1 Knapsack DP)")
    print("Selected parcels:", ", ".join(p["id"] for p in result["selected_parcels"]) or "None")
    print(f"Total weight: {result['total_selected_weight_kg']} kg")
    print(f"Maximum value: {result['knapsack_total_value']}")
    print("\n3) DELIVERY ROUTE (Dijkstra + Nearest Neighbour)")
    print(" -> ".join(result["delivery_route"]))
    for leg in result["route_legs"]:
        print(f"  {leg['from']} to {leg['to']}: {leg['distance_km']} km "
              f"[path: {' -> '.join(leg['shortest_path'])}]")
    print(f"Total tour distance (including return): {result['route_distance_km']} km")
    print("\nResult saved to results/latest_result.json")
    print("=" * 66)


def benchmark():
    """Measure algorithm runtimes over increasing synthetic input sizes."""
    rng = random.Random(42)
    rows = []
    # Sorting and knapsack use generated parcel sets; graph test uses line graphs.
    for n in [10, 20, 40, 80, 120]:
        sample = [{
            "id": f"P{i}", "deadline": rng.randint(1, 30),
            "priority": rng.randint(1, 10), "weight": rng.randint(1, 8),
            "value": rng.randint(10, 100), "destination": f"N{i}"
        } for i in range(n)]

        t0 = time.perf_counter()
        merge_sort_parcels(sample)
        sort_ms = (time.perf_counter() - t0) * 1000

        cap = 50
        t0 = time.perf_counter()
        knapsack_select(sample, cap)
        knapsack_ms = (time.perf_counter() - t0) * 1000

        graph = {f"N{i}": {} for i in range(n)}
        for i in range(n - 1):
            graph[f"N{i}"][f"N{i+1}"] = 1
            graph[f"N{i+1}"][f"N{i}"] = 1
        t0 = time.perf_counter()
        dijkstra(graph, "N0")
        dijkstra_ms = (time.perf_counter() - t0) * 1000

        rows.append({
            "input_size": n, "merge_sort_ms": sort_ms,
            "knapsack_dp_ms": knapsack_ms, "dijkstra_ms": dijkstra_ms
        })

    RESULTS_DIR.mkdir(exist_ok=True)
    csv_path = RESULTS_DIR / "runtime_benchmark.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print("\nRuntime benchmark (milliseconds; machine-dependent)")
    print("n\tMerge Sort\tKnapsack DP\tDijkstra")
    for r in rows:
        print(f"{r['input_size']}\t{r['merge_sort_ms']:.4f}\t\t"
              f"{r['knapsack_dp_ms']:.4f}\t\t{r['dijkstra_ms']:.4f}")
    print(f"Benchmark saved to {csv_path}")
    return rows


def main():
    parser = argparse.ArgumentParser(description="Mini-Courier Planner")
    parser.add_argument("--capacity", type=int, default=15,
                        help="vehicle weight capacity in kg (default: 15)")
    parser.add_argument("--benchmark", action="store_true",
                        help="run runtime experiments")
    args = parser.parse_args()
    if args.benchmark:
        benchmark()
    else:
        run_planner(capacity=args.capacity)


if __name__ == "__main__":
    main()
