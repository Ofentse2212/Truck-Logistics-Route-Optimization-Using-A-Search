"""Regression tests for the route-planning algorithms."""

import unittest

from A_star_search import (
    GRAPH,
    HEURISTIC_TO_COLIGNY,
    WEIGHTS,
    astar,
    dijkstra,
    get_cost,
)


class RouteOptimizerTests(unittest.TestCase):
    def test_expected_route_and_cost(self):
        path, _, cost = astar(
            GRAPH, WEIGHTS, HEURISTIC_TO_COLIGNY, "Disaneng", "Coligny"
        )
        self.assertEqual(
            path,
            ["Disaneng", "Mahikeng", "Bakerville", "Lichtenburg", "Coligny"],
        )
        self.assertEqual(cost, 110)

    def test_astar_matches_dijkstra_baseline(self):
        a_path, _, a_cost = astar(
            GRAPH, WEIGHTS, HEURISTIC_TO_COLIGNY, "Disaneng", "Coligny"
        )
        d_path, _, d_cost = dijkstra(GRAPH, WEIGHTS, "Disaneng", "Coligny")
        self.assertEqual((a_path, a_cost), (d_path, d_cost))

    def test_undirected_weight_lookup(self):
        self.assertEqual(get_cost("Mahikeng", "Disaneng", WEIGHTS), 25)

    def test_unknown_destination_is_rejected(self):
        with self.assertRaises(ValueError):
            dijkstra(GRAPH, WEIGHTS, "Disaneng", "Unknown")


if __name__ == "__main__":
    unittest.main(verbosity=2)
