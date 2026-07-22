"""A* and Dijkstra route planning for a simplified North West road network."""

import heapq

GRAPH = {
    "Disaneng": ["Mahikeng", "Madibogo"],
    "Mahikeng": ["Disaneng", "Mmabatho", "Slurry", "Bakerville", "Madibogo"],
    "Mmabatho": ["Mahikeng", "Slurry"],
    "Slurry": ["Mahikeng", "Mmabatho", "Zeerust", "Groot Marico", "Bakerville"],
    "Zeerust": ["Slurry", "Groot Marico"],
    "Groot Marico": ["Slurry", "Zeerust"],
    "Bakerville": ["Mahikeng", "Slurry", "Lichtenburg"],
    "Lichtenburg": ["Bakerville", "Coligny"],
    "Coligny": ["Lichtenburg", "Ottosdal"],
    "Ottosdal": ["Coligny", "Sannieshof"],
    "Sannieshof": ["Ottosdal", "Delareyville", "Madibogo"],
    "Delareyville": ["Sannieshof"],
    "Madibogo": ["Disaneng", "Mahikeng", "Sannieshof"],
}

WEIGHTS = {
    ("Disaneng", "Mahikeng"): 25,
    ("Disaneng", "Madibogo"): 35,
    ("Mahikeng", "Mmabatho"): 10,
    ("Mahikeng", "Slurry"): 20,
    ("Mahikeng", "Bakerville"): 35,
    ("Mahikeng", "Madibogo"): 30,
    ("Mmabatho", "Slurry"): 15,
    ("Slurry", "Zeerust"): 35,
    ("Slurry", "Groot Marico"): 40,
    ("Slurry", "Bakerville"): 25,
    ("Zeerust", "Groot Marico"): 20,
    ("Bakerville", "Lichtenburg"): 20,
    ("Lichtenburg", "Coligny"): 30,
    ("Coligny", "Ottosdal"): 35,
    ("Ottosdal", "Sannieshof"): 25,
    ("Sannieshof", "Delareyville"): 30,
    ("Madibogo", "Sannieshof"): 35,
}

HEURISTIC_TO_COLIGNY = {
    "Disaneng": 70,
    "Mahikeng": 50,
    "Mmabatho": 55,
    "Slurry": 45,
    "Zeerust": 65,
    "Groot Marico": 75,
    "Bakerville": 30,
    "Lichtenburg": 20,
    "Coligny": 0,
    "Ottosdal": 25,
    "Sannieshof": 40,
    "Delareyville": 55,
    "Madibogo": 60,
}

# Backwards-compatible names used by the original practical.
graph = GRAPH
weights = WEIGHTS
heuristic = HEURISTIC_TO_COLIGNY


def get_cost(a, b, edge_weights):
    """Return an undirected edge cost."""
    try:
        return edge_weights[(a, b)]
    except KeyError:
        try:
            return edge_weights[(b, a)]
        except KeyError as exc:
            raise ValueError(f"No weight found between {a!r} and {b!r}") from exc


def reconstruct_path(came_from, current):
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    return list(reversed(path))


def astar(network, edge_weights, estimates, start, goal):
    """Return (path, visited_order, cost) using A* search."""
    if start not in network or goal not in network:
        raise ValueError("Start and goal must both exist in the graph")
    missing = set(network) - set(estimates)
    if missing:
        raise ValueError(f"Missing heuristic values for: {sorted(missing)}")

    frontier = [(estimates[start], 0, start)]
    came_from = {}
    best_cost = {node: float("inf") for node in network}
    best_cost[start] = 0
    visited_order = []

    while frontier:
        _, queued_cost, current = heapq.heappop(frontier)
        if queued_cost != best_cost[current]:
            continue

        visited_order.append(current)
        if current == goal:
            return reconstruct_path(came_from, current), visited_order, best_cost[goal]

        for neighbor in network[current]:
            candidate = best_cost[current] + get_cost(current, neighbor, edge_weights)
            if candidate < best_cost[neighbor]:
                came_from[neighbor] = current
                best_cost[neighbor] = candidate
                priority = candidate + estimates[neighbor]
                heapq.heappush(frontier, (priority, candidate, neighbor))

    return None, visited_order, float("inf")


def dijkstra(network, edge_weights, start, goal):
    """Use a zero heuristic as a correctness baseline."""
    return astar(network, edge_weights, {node: 0 for node in network}, start, goal)


def main():
    start, goal = "Disaneng", "Coligny"
    path, visited_order, total_cost = astar(
        GRAPH, WEIGHTS, HEURISTIC_TO_COLIGNY, start, goal
    )
    baseline_path, _, baseline_cost = dijkstra(GRAPH, WEIGHTS, start, goal)

    print("=" * 55)
    print("A* SEARCH RESULTS - TRUCK LOGISTICS")
    print("=" * 55)
    print(f"Start: {start}")
    print(f"Goal:  {goal}")
    print(f"Optimal path: {' -> '.join(path)}")
    print(f"Visited order: {' -> '.join(visited_order)}")
    print(f"Total cost: {total_cost} km")
    print(f"Dijkstra check: {baseline_cost} km via {' -> '.join(baseline_path)}")


if __name__ == "__main__":
    main()
