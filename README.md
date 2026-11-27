# Mini-Courier Planner

**Course:** Design & Analysis of Algorithms (ETCCDA302)  
**Project:** Mini-Courier Planner  
**Language:** Python 3.10+  
**Type:** Educational prototype using a sample road network (not live maps).

## Features and algorithms
1. **Merge Sort** prioritizes parcels by earliest deadline, then higher priority, then parcel ID.
2. **0/1 Knapsack Dynamic Programming** selects a high-value subset within the vehicle's weight capacity.
3. **Dijkstra's Algorithm** calculates shortest paths on the weighted road graph.
4. **Nearest Neighbour TSP approximation** visits selected delivery locations and returns to the depot.
5. **Performance testing** measures runtime for increasing input sizes and saves a CSV file.

## Project structure
```
Mini_Courier_Planner/
├── mini_courier_planner.py
├── data/
│   ├── parcels.json
│   └── road_network.json
├── results/
│   ├── latest_result.json       (created after execution)
│   └── runtime_benchmark.csv    (created by benchmark)
├── report/
│   └── Mini_Courier_Planner_Report.docx
└── README.md
```

## Requirements
- Python 3.10 or newer
- No third-party package is needed to run the application.

## Execution
Open a terminal in this folder and run:
```bash
python mini_courier_planner.py
```
Change vehicle capacity:
```bash
python mini_courier_planner.py --capacity 20
```
Run performance experiments:
```bash
python mini_courier_planner.py --benchmark
```

## Input format
- `parcels.json`: each parcel has `id`, `deadline`, `priority`, `weight`, `value`, and `destination`.
- `road_network.json`: weighted adjacency-list graph. Each edge weight is distance in kilometres.
- The graph is undirected and has non-negative weights. Every destination must be a graph node.

## Design assumptions
- A vehicle has a fixed weight capacity, default 15 kg.
- Parcel weights are integer kilograms for the DP table.
- Parcel `value` is an educational priority/benefit score; it is not currency.
- The route is planned for the unique destinations of selected parcels.
- Road distances are sample distances, not real-world distances.
- The route returns to the depot after the final stop.
- Nearest Neighbour is a heuristic; it does not guarantee the globally shortest TSP tour.

## Complexity
Let n be number of parcels, W be capacity in integer weight units, V graph vertices, E graph edges, and k selected delivery locations.
- Merge Sort: O(n log n) time and O(n) auxiliary space.
- 0/1 Knapsack DP: O(nW) time and O(nW) space with the displayed 2D table.
- Dijkstra with a binary heap: O((V + E) log V) time and O(V) auxiliary space (excluding graph storage).
- Nearest Neighbour: O(k^2) time using a simple scan for the next closest unvisited location.
- All-pairs shortest paths in this implementation: Dijkstra from each vertex, approximately O(V(V + E) log V).
- Benchmark timings depend on the computer, Python version, and current system load.

## Limitations and future improvements
- Replace sample distances with validated road-network data and traffic-aware travel times.
- Use a more advanced TSP heuristic (2-opt) or exact solver for small instances.
- Use a one-dimensional knapsack DP to reduce memory when reconstruction is handled separately.
- Add delivery time windows, multiple vehicles, fuel cost, and capacity dimensions.
- Add input validation and a graphical interface for operational use.

## Academic note
This is a working prototype and a learning aid. Review the algorithms, run the code yourself, update the sample data if required by your lab syllabus, and be ready to explain every function during the viva.
