# Truck-Logistics-Route-Optimization-Using-A-Search
A* Search algorithm implementation for truck logistics route optimization in Mahikeng Local Municipality. CMPG 313 AI Practical 5 — finds the optimal delivery route from Disaneng to Coligny using heuristic-guided graph traversal with f(n)=g(n)+h(n), minimizing total travel cost for Truck Logistics fleet operations.
# CMPG 313 - Lab 5: A* Search Route Optimization

## Truck Logistics - Mahikeng Local Municipality

### Optimal Route Found
**Path:** Disaneng → Mahikeng → Bakerville → Lichtenburg → Coligny

### Results
- **Total Cost:** 110 km
- **Start Node:** Disaneng
- **Goal Node:** Coligny
- **Visited Order:** Disaneng → Mahikeng → Bakerville → Mmabatho → Slurry → Madibogo → Lichtenburg → Coligny

### Files
- `A_star_search.py` - Main A* algorithm implementation
- `A_star_search_testcase.py` - Simulation and output display

### Algorithm Details
- Uses `f(n) = g(n) + h(n)` where:
  - `g(n)` = actual cost from start to node n
  - `h(n)` = heuristic estimate from node n to goal
