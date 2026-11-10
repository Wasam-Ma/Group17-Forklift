"""Regression tests for SSP checks, diagnostics and shared stochastic evaluation."""

import math
import unittest
from mdp_planner import Config, GridMap, MDPPlanner
from astar_planner import AStarPlanner
from evaluation import policy_model, rollout, evaluate_policy, astar_feedback_policy
from validate_mdp import deterministic_checks, test_maps as validation_maps


class ValidationTests(unittest.TestCase):
    def test_gamma_one_all_cells_match_astar(self):
        result = deterministic_checks()
        self.assertGreater(result['reachable_cells_checked'], 100)
        self.assertGreater(result['unreachable_cells_checked'], 0)

    def test_gamma_one_restrictions(self):
        with self.assertRaises(ValueError):
            Config(discount=1, intended_probability=0.8)
        with self.assertRaises(ValueError):
            Config(discount=1, intended_probability=1, step_reward=0)
        Config(discount=1, intended_probability=1)

    def test_analytic_stochastic_one_step_corridor(self):
        planner = MDPPlanner(GridMap([[0, 0]]), Config(tolerance=1e-10))
        result = planner.plan((0, 0), (1, 0))
        # V = 0.8*100 + 0.2*(-100 + gamma*V).
        expected = 60 / (1-0.2*0.95)
        self.assertAlmostEqual(result.values[0, 0], expected, places=8)
        self.assertEqual(result.policy[0, 0], 0)
        self.assertEqual(len(result.deltas), result.iterations)
        self.assertLess(result.deltas[-1], planner.config.tolerance)
        self.assertLess(result.residual, planner.config.tolerance)

    def test_boundaries_and_no_intended_collisions(self):
        for name, (rows, start, goal) in validation_maps().items():
            planner = MDPPlanner(GridMap(rows, resolution=0.5), Config(tolerance=1e-4))
            result = planner.plan(start, goal)
            if name == 'enclosed_goal':
                self.assertEqual(result.status, 'unreachable')
                continue
            self.assertTrue(result.converged)
            for state, action in result.policy.items():
                self.assertFalse(planner._move(state, action)[1])
            updated = planner.bellman_update(result.values, goal)
            self.assertAlmostEqual(max(abs(updated[s]-result.values[s]) for s in updated), result.residual)

    def test_discounted_rollout_and_solver_simulator_match(self):
        planner = MDPPlanner(GridMap([[0]*5]), Config(intended_probability=1))
        result = planner.plan((0, 0), (4, 0))
        model = policy_model(planner, result.policy, (4, 0))
        run = rollout(planner, model, (0, 0), (4, 0), 0, 10)
        expected = -1 - 0.95 - 0.95**2 + 100*0.95**3
        self.assertAlmostEqual(run['discounted_return'], expected)
        self.assertAlmostEqual(run['discounted_return'], result.values[0, 0])
        stochastic = MDPPlanner(GridMap([[0]*5 for _ in range(5)]))
        solved = stochastic.plan((0, 0), (4, 4))
        model = policy_model(stochastic, solved.policy, (4, 4))
        for seed in range(20):
            a = rollout(stochastic, model, (0, 0), (4, 4), seed, 100)
            b = stochastic.simulate(solved, (0, 0), (4, 4), seed, 100)
            self.assertAlmostEqual(a['discounted_return'], b['discounted_return'], places=10)
            self.assertEqual(a['collision_attempts'], b['collision_attempts'])
            self.assertEqual(a['success'], b['status'] == 'success')

    def test_fixed_policy_value_and_astar_feedback(self):
        rows, start, goal = validation_maps()['obstacles_unknown']
        planner = MDPPlanner(GridMap(rows, resolution=0.5))
        result = planner.plan(start, goal)
        model = policy_model(planner, result.policy, goal)
        value = evaluate_policy(planner, model, goal)[start]
        self.assertLessEqual(abs(value-result.values[start]), result.residual/(1-planner.config.discount)+1e-8)
        policy = astar_feedback_policy(AStarPlanner(planner.grid), goal, result.values)
        for state, action in policy.items():
            self.assertFalse(planner._move(state, action)[1])
        with self.assertRaises(ValueError):
            policy_model(planner, {start: 99}, goal)

    def test_timeout_retains_return_and_terminal_reward_once(self):
        planner = MDPPlanner(GridMap([[0]*5]), Config(intended_probability=1))
        result = planner.plan((0, 0), (4, 0))
        model = policy_model(planner, result.policy, (4, 0))
        run = rollout(planner, model, (0, 0), (4, 0), 0, 2)
        self.assertFalse(run['success'])
        self.assertAlmostEqual(run['discounted_return'], -1.95)
        terminal = rollout(planner, model, (4, 0), (4, 0), 0, 10)
        self.assertTrue(terminal['success'])
        self.assertEqual(terminal['discounted_return'], 0)


if __name__ == '__main__':
    unittest.main()
