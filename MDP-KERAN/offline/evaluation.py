"""Common stochastic execution model and statistical summaries for both planners."""

import math
import random
import statistics
from mdp_planner import DIRECTIONS


def astar_feedback_policy(planner, goal, states):
    """Follow A*; after a slip, replan from the observed cell to the same goal.

    Cache each state's first action. This avoids an arbitrary snap-to-path rule
    and gives A* the same perfect state feedback available to the MDP policy.
    """
    policy = {}
    for state in states:
        if state == goal:
            continue
        result = planner.plan(state, goal)
        if result.status != 'success':
            raise ValueError('A* cannot reach the goal from ' + str(state))
        target = result.path[1]
        policy[state] = DIRECTIONS.index((target[0] - state[0], target[1] - state[1]))
    return policy


def policy_model(planner, policy, goal):
    """Use exactly the solver's rewards and stochastic transitions."""
    for state, action in policy.items():
        if action not in planner.admissible_actions(state):
            raise ValueError('Policy commands a blocked intended move')
    return {s: planner.transitions(s, a, goal) for s, a in policy.items()}


def rollout(planner, model, start, goal, seed, max_steps):
    rng = random.Random(seed)
    state, reward, discount = start, 0.0, 1.0
    collisions, distance, steps = 0, 0.0, 0
    clearance = planner.clearance[start]
    for step in range(max_steps):
        if state == goal:
            break
        sample, cumulative = rng.random(), 0.0
        outcomes = model[state]
        selected = outcomes[-1]
        for outcome in outcomes:
            cumulative += outcome.probability
            if sample < cumulative:
                selected = outcome
                break
        reward += discount * selected.reward
        discount *= planner.config.discount
        collisions += int(selected.collision)
        distance += math.dist(state, selected.next_state) * planner.grid.resolution
        state = selected.next_state
        clearance = min(clearance, planner.clearance[state])
        steps = step + 1
    return dict(success=state == goal, steps=steps, discounted_return=reward,
                collision_attempts=collisions, distance_m=distance,
                min_clearance_m=clearance)


def evaluate_policy(planner, model, goal, tolerance=1e-10, max_iterations=10000):
    """Compute the fixed-policy expected return, independent of Monte Carlo."""
    if planner.config.discount >= 1:
        raise ValueError('Fixed-policy evaluation requires discount < 1')
    values = dict.fromkeys(model, 0.0)
    values[goal] = 0.0
    for _ in range(max_iterations):
        updated = {goal: 0.0}
        for state, outcomes in model.items():
            updated[state] = sum(o.probability * (o.reward + planner.config.discount * values[o.next_state]) for o in outcomes)
        delta = max(abs(updated[s] - values[s]) for s in values)
        values = updated
        if delta < tolerance:
            return values
    raise RuntimeError('Fixed-policy evaluation did not converge')


def summarize(runs):
    n = len(runs)
    if n < 2:
        raise ValueError('At least two trials are required')
    returns = [r['discounted_return'] for r in runs]
    mean = statistics.mean(returns)
    se = statistics.stdev(returns) / math.sqrt(n)
    successes = sum(r['success'] for r in runs)
    p, z = successes / n, 1.96
    center = (p + z*z/(2*n)) / (1 + z*z/n)
    half = z * math.sqrt(p*(1-p)/n + z*z/(4*n*n)) / (1 + z*z/n)
    clearances = [r['min_clearance_m'] for r in runs]
    return dict(trials=n, successes=successes, timeouts=n-successes,
                success_rate=p, success_ci95=[center-half, center+half],
                mean_discounted_return=mean, return_standard_error=se,
                return_ci95=[mean-1.96*se, mean+1.96*se],
                mean_collision_attempts=statistics.mean(r['collision_attempts'] for r in runs),
                collision_trial_rate=sum(r['collision_attempts'] > 0 for r in runs)/n,
                mean_min_clearance_m=statistics.mean(clearances) if all(math.isfinite(c) for c in clearances) else None,
                mean_distance_m=statistics.mean(r['distance_m'] for r in runs),
                mean_steps=statistics.mean(r['steps'] for r in runs))
