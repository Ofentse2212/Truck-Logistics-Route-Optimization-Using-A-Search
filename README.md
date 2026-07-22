# Truck Logistics Route Optimisation with A*

A route-planning prototype that uses A* search to find a low-cost path through a simplified road network around Mahikeng and neighbouring North West towns.

The original practical asked a technical question: can a heuristic guide a truck from Disaneng to Coligny efficiently? The wider motivation is social and operational. Better routing can reduce wasted fuel, time and transport costs—factors that affect both businesses and the communities they serve.

> **Important:** Distances and connections in this educational dataset are simplified. This repository is an algorithm demonstration, not a live navigation system.

## Result

- **Start:** Disaneng
- **Destination:** Coligny
- **Route:** Disaneng → Mahikeng → Bakerville → Lichtenburg → Coligny
- **Modelled cost:** 110 km

## What changed in the portfolio version

- Separated reusable algorithm code from command-line output
- Added validation for unknown nodes and missing heuristics
- Ignored stale priority-queue entries
- Added Dijkstra as a correctness baseline
- Added automated tests for route, cost and edge handling
- Documented the assumptions and real-world limitations

## Run it

```bash
python A_star_search.py
python A_star_search_testcase.py
```

No third-party packages are required.

## How A* works

A* chooses the next location using:

```text
f(n) = g(n) + h(n)
```

- `g(n)`: known travel cost from the starting point
- `h(n)`: estimated remaining cost to the destination
- `f(n)`: combined priority

Dijkstra uses `h(n) = 0` for every node. Matching its final cost provides a useful check for this dataset.

## Responsible next steps

A real logistics tool would require verified road distances, current road conditions, vehicle constraints and transparent handling of uncertainty. A future version could accept map data, compare fuel consumption and visualise routes without claiming that a classroom dataset represents live roads.

## Author

Built by Ofentse Seko while exploring how artificial intelligence and optimisation can support practical, locally relevant decisions.
