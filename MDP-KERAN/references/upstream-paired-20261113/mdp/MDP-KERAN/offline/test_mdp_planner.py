"""Behavioral and numerical tests using only unittest."""

import math
import unittest
from mdp_planner import Config, GridMap, MDPPlanner


class PlannerTests(unittest.TestCase):
    def planner(self, rows, **kwargs):
        return MDPPlanner(GridMap(rows), Config(**kwargs))

    def test_probabilities_and_slip_directions(self):
        planner = self.planner([[0] * 5 for _ in range(5)])
        outcomes = planner.transitions((2, 2), 0, (4, 4))
        self.assertEqual([o.next_state for o in outcomes], [(3, 2), (3, 1), (3, 3)])
        self.assertAlmostEqual(sum(o.probability for o in outcomes), 1.0)
        self.assertAlmostEqual(outcomes[0].probability, 0.8)
        self.assertAlmostEqual(outcomes[1].probability, 0.1)

    def test_collision_stays_in_place(self):
        planner = self.planner([[0, 100], [0, 0]])
        outcome = planner.transitions((0, 0), 0, (1, 1))[0]
        self.assertTrue(outcome.collision)
        self.assertEqual(outcome.next_state, (0, 0))
        self.assertEqual(outcome.reward, -100)
        self.assertTrue(planner.transitions((0, 0), 4, (1, 1))[0].collision)

    def test_no_corner_cutting(self):
        planner = self.planner([[0, 100], [100, 0]])
        self.assertTrue(planner.transitions((0, 0), 1, (1, 1))[0].collision)
        self.assertEqual(planner.plan((0, 0), (1, 1)).status, "unreachable")

    def test_terminal_goal_and_exact_values(self):
        planner = self.planner([[0, 0, 0]], intended_probability=1.0, proximity_cost=0)
        result = planner.plan((0, 0), (2, 0))
        self.assertEqual(result.status, "success")
        self.assertEqual(result.values[(2, 0)], 0)
        self.assertAlmostEqual(result.values[(1, 0)], 100)
        self.assertAlmostEqual(result.values[(0, 0)], -1 + 0.95 * 100)
        self.assertEqual(planner.transitions((2, 0), 0, (2, 0))[0].reward, 0)
        self.assertEqual(result.path, [(0, 0), (1, 0), (2, 0)])

    def test_unknown_and_proximity_penalties(self):
        planner = self.planner([[0, -1, 0], [0, 0, 100]], proximity_radius=2)
        outcome = planner.transitions((0, 0), 0, (2, 0))[0]
        distance = math.hypot(0.5, 0.5)
        self.assertAlmostEqual(outcome.reward, -1 - 4 - 3 * (1 - distance / 2))

    def test_unknown_region_is_traversable(self):
        planner = self.planner([[0, -1, 0]], intended_probability=1)
        self.assertEqual(planner.plan((0, 0), (2, 0)).status, "success")

    def test_unknown_cost_changes_route(self):
        rows = [[0] * 7 for _ in range(5)]
        rows[2][3] = -1
        planner = self.planner(rows, intended_probability=1, unknown_cost=50)
        result = planner.plan((1, 2), (5, 2))
        self.assertEqual(result.status, "success")
        self.assertNotIn((3, 2), result.path)

    def test_inflation_uses_meters(self):
        rows = [[0] * 7 for _ in range(7)]
        rows[3][3] = 100
        planner = MDPPlanner(GridMap(rows, resolution=0.5), Config(robot_radius=0.3))
        self.assertIn((4, 3), planner.blocked)
        self.assertNotIn((4, 4), planner.blocked)
        self.assertIn((0, 3), planner.blocked)

    def test_invalid_and_unreachable(self):
        planner = self.planner([[0, 100, 0], [0, 100, 0]])
        self.assertEqual(planner.plan((-1, 0), (2, 0)).status, "invalid_start")
        self.assertEqual(planner.plan((0, 0), (1, 0)).status, "invalid_goal")
        self.assertEqual(planner.plan((0, 0), (2, 0)).status, "unreachable")

    def test_start_is_goal(self):
        result = self.planner([[0]]).plan((0, 0), (0, 0))
        self.assertEqual(result.status, "success")
        self.assertEqual(result.path, [(0, 0)])

    def test_iteration_limit(self):
        result = self.planner([[0] * 10], max_iterations=1).plan((0, 0), (9, 0))
        self.assertEqual(result.status, "not_converged")
        self.assertFalse(result.converged)
        self.assertEqual(result.path, [])

    def test_policy_cycle_is_not_success(self):
        result = self.planner([[0, 0, 0]], discount=0,
                              intended_probability=1, step_reward=200,
                              collision_reward=10).plan((0, 0), (2, 0))
        self.assertEqual(result.status, "policy_cycle")
        self.assertEqual(result.path, [])

    def test_replanning_and_stale_policy(self):
        planner = self.planner([[0] * 5 for _ in range(5)], intended_probability=1)
        result = planner.plan((0, 2), (4, 2))
        rows = [[0] * 5 for _ in range(5)]
        obstacle = result.path[2]
        rows[obstacle[1]][obstacle[0]] = 100
        planner.update_map(GridMap(rows))
        updated = planner.plan((0, 2), (4, 2))
        self.assertEqual(updated.status, "success")
        self.assertNotIn(obstacle, updated.path)
        with self.assertRaises(ValueError):
            planner.simulate(result, (0, 2), (4, 2))

    def test_seeded_simulation_and_timeout(self):
        planner = self.planner([[0] * 5 for _ in range(5)])
        result = planner.plan((1, 2), (3, 2))
        a = planner.simulate(result, (1, 2), (3, 2), seed=42)
        self.assertEqual(a, planner.simulate(result, (1, 2), (3, 2), seed=42))
        self.assertEqual(a["status"], "success")
        self.assertEqual(planner.simulate(result, (1, 2), (3, 2), max_steps=0)["status"], "timeout")

    def test_bellman_residual(self):
        planner = self.planner([[0] * 4 for _ in range(4)])
        goal = (3, 3)
        result = planner.plan((0, 0), goal)
        residual = 0
        for state in result.policy:
            q = [sum(o.probability * (o.reward + planner.config.discount * result.values[o.next_state])
                     for o in planner.transitions(state, action, goal)) for action in planner.admissible_actions(state)]
            residual = max(residual, abs(max(q) - result.values[state]))
            self.assertAlmostEqual(q[planner.admissible_actions(state).index(result.policy[state])], max(q))
        self.assertAlmostEqual(residual, result.residual)
        self.assertLessEqual(residual, planner.config.tolerance)

    def test_map_conversions_and_snapshot(self):
        rows = [[0] * 3 for _ in range(2)]
        grid = GridMap(rows, resolution=0.2, origin=(10, -3), origin_yaw=math.pi / 3)
        rows[0][0] = 100
        self.assertEqual(grid.rows[0][0], 0)
        for y in range(2):
            for x in range(3):
                self.assertEqual(grid.world_to_cell(*grid.cell_to_world((x, y))), (x, y))
        self.assertEqual(GridMap.from_flat([0, -1, 100, 0], 2, 2).rows, ((0, -1), (100, 0)))

    def test_input_validation(self):
        for rows in ([], [[0], [0, 0]], [[101]], [[-2]]):
            with self.assertRaises(ValueError):
                GridMap(rows)
        for kwargs in ({"discount": 1}, {"intended_probability": 0}, {"robot_radius": -1},
                       {"tolerance": 0}, {"max_iterations": 1.5}, {"goal_reward": math.nan}):
            with self.assertRaises(ValueError):
                Config(**kwargs)


if __name__ == "__main__":
    unittest.main()
