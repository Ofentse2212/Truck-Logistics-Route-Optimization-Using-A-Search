import time

# Import the A* function and variables from the main file
from A_star_search import astar, graph, weights, heuristic

def simulate_path(path, visit_order, optimal_path, tot_cost):
    print("\n Truck traveling...\n")
    for node in path:
        print(f"Car is now at: {node}")
        time.sleep(0.5)  # Reduced sleep for faster demonstration
    print("\nDestination reached!")

    print("\nVisited Order:", visit_order)
    print("Optimal Path:", optimal_path)
    print("Total Cost:", tot_cost)


# Run the A* algorithm
start = "Disaneng"
goal = "Coligny"

path, visited_order, total_cost = astar(graph, weights, heuristic, start, goal)

# Call the simulation with correct parameters
simulate_path(path, visited_order, path, total_cost)