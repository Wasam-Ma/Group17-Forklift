"""Reproducible solver checks, 1000-trial experiments and report-ready figures."""

import argparse
import csv
import json
import math
import random
import statistics
from pathlib import Path
from mdp_planner import Config, GridMap, MDPPlanner, DIRECTIONS
from astar_planner import AStarPlanner
from evaluation import astar_feedback_policy, policy_model, rollout, summarize, evaluate_policy


def test_maps():
    obstacle = [[0]*14 for _ in range(10)]
    for y in range(2, 7):
        obstacle[y][7] = 100
    for y in range(6, 9):
        for x in range(2, 6):
            obstacle[y][x] = -1
    wall = [[0]*10 for _ in range(7)]
    for x in range(10):
        wall[0][x] = 100
    narrow = [[100]*9, [0]*9, [100]*9]
    enclosed = [[0]*7 for _ in range(7)]
    for x, y in ((2, 2), (3, 2), (4, 2), (2, 3), (4, 3), (2, 4), (3, 4), (4, 4)):
        enclosed[y][x] = 100
    return {'obstacles_unknown': (obstacle, (2, 4), (11, 4)),
            'wall_start': (wall, (1, 1), (8, 4)),
            'narrow_corridor': (narrow, (0, 1), (8, 1)),
            'enclosed_goal': (enclosed, (0, 0), (3, 3))}


def deterministic_checks():
    """Compare every free cell against equal-step A*, not geometric A*."""
    cfg = Config(discount=1, intended_probability=1, proximity_cost=0,
                 unknown_cost=0, tolerance=1e-10)
    maps = list(test_maps().values()) + [([[0]*5], (0, 0), (4, 0)),
                                        ([[0]*3 for _ in range(3)], (0, 0), (2, 2))]
    rng = random.Random(817)
    for _ in range(12):
        rows = [[100 if rng.random() < 0.25 else 0 for _ in range(7)] for _ in range(7)]
        rows[6][6] = 0
        maps.append((rows, (6, 6), (6, 6)))
    checked, unreachable = 0, 0
    for rows, _, goal in maps:
        grid = GridMap(rows, resolution=0.5)
        mdp, astar = MDPPlanner(grid, cfg), AStarPlanner(grid, cfg, cost_mode='steps')
        solved = mdp.plan(goal, goal)
        if not solved.converged:
            raise AssertionError('Deterministic solver failed to converge')
        for state in mdp.states:
            baseline = astar.plan(state, goal)
            if baseline.status == 'unreachable':
                assert mdp.plan(state, goal).status == 'unreachable'
                unreachable += 1
                continue
            current, seen, steps = state, set(), 0
            while current != goal:
                assert current not in seen, 'Deterministic policy cycle'
                seen.add(current)
                action = solved.policy[current]
                current, collision = mdp._move(current, action)
                assert not collision
                steps += 1
            assert steps == baseline.path_cost, (state, steps, baseline.path_cost)
            expected = 0.0 if steps == 0 else 100.0 - (steps - 1)
            assert abs(solved.values[state] - expected) < 1e-9
            checked += 1
    line = MDPPlanner(GridMap([[0]*5]), cfg).plan((0, 0), (4, 0))
    square = MDPPlanner(GridMap([[0]*3 for _ in range(3)]), cfg).plan((0, 0), (2, 2))
    assert [line.values[x, 0] for x in range(5)] == [97, 98, 99, 100, 0]
    assert square.values[0, 0] == 99 and square.values[1, 1] == 100
    return dict(maps=len(maps), reachable_cells_checked=checked, unreachable_cells_checked=unreachable,
                line_1x5=[line.values[x, 0] for x in range(5)],
                square_3x3={'V(0,0)': square.values[0, 0], 'V(1,1)': square.values[1, 1], 'V(goal)': 0})


def save_csv(path, records):
    if not records:
        return
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def figures(output, results, summaries):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for name, (_, result) in results.items():
        ax.plot(range(1, len(result.deltas)+1), [math.log10(max(d, 1e-16)) for d in result.deltas], label=name)
    ax.axhline(-4, color='black', linestyle='--', label='epsilon = 1e-4')
    ax.set(xlabel='Value iteration', ylabel='log10(max |V_new - V_old|)', title='Value iteration convergence')
    ax.grid(alpha=0.25)
    ax.legend()
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(output / ('convergence.' + ext), dpi=220)
    plt.close(fig)
    fig, axes = plt.subplots(1, len(results), figsize=(15, 4.5), squeeze=False)
    for ax, (name, (planner, result)) in zip(axes[0], results.items()):
        data = np.full((planner.grid.height, planner.grid.width), np.nan)
        for (x, y), residual in result.bellman_residuals.items():
            data[y, x] = residual
        im = ax.imshow(data, origin='lower', cmap='magma', vmin=0, vmax=1e-4)
        ax.set(title=name + '\nmax residual = %.2g' % result.residual, xlabel='Grid x', ylabel='Grid y')
        fig.colorbar(im, ax=ax, shrink=0.7)
    fig.suptitle('Independent Bellman update: |T(V) - V| (masked cells excluded)')
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(output / ('bellman_residuals.' + ext), dpi=220)
    plt.close(fig)
    names = list(results)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8))
    metrics = [('success_rate', 'Success rate'), ('mean_collision_attempts', 'Mean collision attempts / trial'),
               ('mean_min_clearance_m', 'Mean minimum obstacle clearance (m)')]
    for ax, (metric, title) in zip(axes, metrics):
        for j, algorithm in enumerate(('mdp', 'astar')):
            values = [summaries[n][algorithm][metric] for n in names]
            positions = np.arange(len(names)) + (j-0.5)*0.35
            ax.bar(positions, values, width=0.35, label=algorithm.upper(), color=('#ef633d', '#2581d4')[j])
            if metric == 'success_rate':
                intervals = [summaries[n][algorithm]['success_ci95'] for n in names]
                ax.errorbar(positions, values,
                            yerr=[[max(0, v-ci[0]) for v, ci in zip(values, intervals)],
                                  [max(0, ci[1]-v) for v, ci in zip(values, intervals)]], fmt='none', ecolor='black', capsize=3)
        ax.set_title(title)
        ax.set_xticks(np.arange(len(names)), names, rotation=15, ha='right')
        ax.legend()
    trial_count = summaries[names[0]]['mdp']['trials']
    fig.suptitle(f'Shared stochastic model, {trial_count} trials per algorithm and map; success bars: Wilson 95% CI')
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(output / ('monte_carlo_comparison.' + ext), dpi=220)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for i, name in enumerate(names):
        summary = summaries[name]['mdp']
        ax.errorbar(i, summary['mean_discounted_return'], yerr=1.96*summary['return_standard_error'],
                    fmt='o', color='#2581d4', capsize=5, label='MC mean +/- 95% CI' if i == 0 else None)
        ax.scatter(i, summary['solver_start_value'], marker='x', s=90, color='#ef633d', label='Solver V(start)' if i == 0 else None)
    ax.set_xticks(range(len(names)), names)
    ax.set(ylabel='Discounted return', title='Monte Carlo return versus solver value')
    ax.legend()
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(output / ('value_calibration.' + ext), dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=1000)
    parser.add_argument('--seed', type=int, default=20261108)
    parser.add_argument('--max-steps', type=int, default=1000)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'validation')
    args = parser.parse_args()
    if args.trials < 2 or args.max_steps < 1:
        parser.error('trials >= 2 and max-steps >= 1 are required')
    args.output.mkdir(parents=True, exist_ok=True)
    checks = deterministic_checks()
    results, summaries, raw, history, residual_rows = {}, {}, [], [], []
    cfg = Config(tolerance=1e-4, proximity_radius=1.0)
    blocked_status = None
    for name, (rows, start, goal) in test_maps().items():
        planner = MDPPlanner(GridMap(rows, resolution=0.5), cfg)
        result = planner.plan(start, goal)
        if name == 'enclosed_goal':
            assert result.status == 'unreachable'
            blocked_status = 'unreachable (blocked route)'
            continue
        assert result.converged, name
        assert result.residual < cfg.tolerance
        assert all(a in planner.admissible_actions(s) for s, a in result.policy.items())
        results[name] = (planner, result)
        for i, delta in enumerate(result.deltas, 1):
            history.append(dict(scenario=name, iteration=i, delta=delta, log10_delta=math.log10(delta) if delta > 0 else '-inf'))
        for (x, y), residual in result.bellman_residuals.items():
            residual_rows.append(dict(scenario=name, x=x, y=y, value=result.values[x,y], residual=residual))
        astar = AStarPlanner(planner.grid, cfg)
        policies = {'mdp': result.policy, 'astar': astar_feedback_policy(astar, goal, result.values)}
        summaries[name] = {}
        runs_by_algorithm = {}
        for algorithm, policy in policies.items():
            model = policy_model(planner, policy, goal)
            exact = evaluate_policy(planner, model, goal)[start]
            runs = [rollout(planner, model, start, goal, args.seed+i, args.max_steps) for i in range(args.trials)]
            runs_by_algorithm[algorithm] = runs
            for i, run in enumerate(runs):
                raw.append(dict(scenario=name, algorithm=algorithm, trial=i, seed=args.seed+i, **run))
            summary = summarize(runs)
            max_reward = max(abs(o.reward) for outcomes in model.values() for o in outcomes)
            tail_bound = max_reward * cfg.discount ** args.max_steps / (1-cfg.discount)
            summary.update(policy_expected_return=exact, truncation_tail_bound=tail_bound)
            if algorithm == 'mdp':
                summary.update(solver_start_value=result.values[start],
                               solver_policy_value_error=abs(exact-result.values[start]),
                               mc_value_error=summary['mean_discounted_return']-result.values[start])
                allowed = 3*summary['return_standard_error'] + tail_bound + result.residual/(1-cfg.discount) + 1e-8
                summary['mc_within_3se_tolerance'] = abs(summary['mc_value_error']) <= allowed
                assert summary['solver_policy_value_error'] <= result.residual/(1-cfg.discount) + 1e-8
            summaries[name][algorithm] = summary
        diffs = [a['collision_attempts']-m['collision_attempts'] for a, m in zip(runs_by_algorithm['astar'], runs_by_algorithm['mdp'])]
        mean = statistics.mean(diffs)
        se = statistics.stdev(diffs)/math.sqrt(args.trials)
        summaries[name]['collision_difference_astar_minus_mdp'] = dict(mean=mean, ci95=[mean-1.96*se, mean+1.96*se])
        print(name, 'V(start)=', result.values[start], 'MC=', summaries[name]['mdp']['mean_discounted_return'],
              'collisions MDP/A*=', summaries[name]['mdp']['mean_collision_attempts'], summaries[name]['astar']['mean_collision_attempts'])
    save_csv(args.output / 'trials.csv', raw)
    save_csv(args.output / 'convergence.csv', history)
    save_csv(args.output / 'bellman_residuals.csv', residual_rows)
    report = dict(seed=args.seed, trials=args.trials, max_steps=args.max_steps, config=vars(cfg),
                  deterministic_checks=checks, blocked_route=blocked_status, scenarios=summaries)
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    figures(args.output, results, summaries)
    lines = ['# MDP 求解器与不确定性验证报告', '',
             f'固定种子起点：{args.seed}；每张可达地图每个算法 {args.trials} 次；步数上限 {args.max_steps}。', '',
             '## 确定性校验', '',
             f"p=1、gamma=1、关闭未知/近障碍惩罚：{checks['maps']} 张地图，{checks['reachable_cells_checked']} 个可达起点的策略步数与等步长 A* 完全一致；{checks['unreachable_cells_checked']} 个不可达起点均输出 unreachable。", '',
             '1×5 手算值（目标在最后一格）：[97, 98, 99, 100, 0]；3×3：V(0,0)=99、V(1,1)=100、V(goal)=0。终点 +100 替代该步 −1，故距目标 n≥1 步时 V=100−(n−1)。', '',
             '目标被包围时返回 unreachable（blocked route），不伪造有限价值。', '',
             '## 随机执行结果', '',
             '| 场景 | V(start) | MDP采样均值 [95%区间] | MDP/A*成功率 | MDP/A*平均碰撞尝试 | MDP/A*平均最小间距(m) |',
             '|---|---:|---|---|---|---|']
    for name, summary in summaries.items():
        m, a = summary['mdp'], summary['astar']
        lo, hi = m['return_ci95']
        lines.append(f"| {name} | {m['solver_start_value']:.4f} | {m['mean_discounted_return']:.4f} [{lo:.4f}, {hi:.4f}] | {m['success_rate']:.1%}/{a['success_rate']:.1%} | {m['mean_collision_attempts']:.3f}/{a['mean_collision_attempts']:.3f} | {m['mean_min_clearance_m']:.3f}/{a['mean_min_clearance_m']:.3f} |")
    lines += ['', '## 收敛与统计解释', '']
    for name, (_, result) in results.items():
        summary = summaries[name]
        diff = summary['collision_difference_astar_minus_mdp']
        lines.append(f"- {name}：{result.iterations} 次迭代，末次差值 {result.deltas[-1]:.3g}，独立 Bellman 最大残差 {result.residual:.3g}；采样值三标准误差校验：{summary['mdp']['mc_within_3se_tolerance']}。A*−MDP 平均碰撞差 {diff['mean']:.3f}，配对近似95%区间 {diff['ci95']}。")
    lines += ['', '每次记录 delta=max|V_new−V_old|，低于1e−4后停止；另外重新生成转移并执行一次 Bellman 更新。log10(0) 在原始 CSV 中为 −inf，图中仅为显示截断到 −16。', '',
              '## 实验约定与限制', '',
              '- 两者均获得精确当前栅格位置，使用相同0.8/0.1/0.1转移、奖励、碰撞停留和步数上限。相同试验编号使用相同随机种子；A*滑移后从实际位置重新规划，缓存首动作只为加速。',
              '- A*随机执行基线仍最小化几何米数；确定性正确性校验才使用等步长A*，避免不同优化目标造成假错误。',
              '- 折扣回报从第一步gamma^0开始，终点奖励仅计一次；超时保留实际累计回报，不丢弃失败样本。summary.json记录最坏截断尾项上界。',
              '- 回报95%区间为均值正态近似，成功率为Wilson区间；三标准误差只作为统计诊断，不是确定性证明。额外固定策略期望求解验证V(start)。',
              '- 碰撞为抽象模型中的碰撞尝试，车辆仍停在原格；最小间距为所访问单元中心到占据方格的距离，包含起点/终点，不包含地图外边界，不是连续车体扫掠距离。',
              '- 只在配对碰撞差区间整体大于0时，支持该测试场景中MDP碰撞更少。窄通道两者可能无差异；不能外推到Gazebo整机成功率或声称普遍优于A*。',
              '- 纯Python网格实验，无ROS、控制器或物理模型。', '',
              '## 输出文件', '',
              'convergence、bellman_residuals、monte_carlo_comparison、value_calibration 均提供 PNG 和 PDF；trials.csv保存全部原始试验；summary.json保存参数与统计；convergence.csv和bellman_residuals.csv保存数值。']
    (args.output / 'validation_report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    if not all(s['mdp']['mc_within_3se_tolerance'] for s in summaries.values()):
        raise SystemExit('Monte Carlo calibration flagged: inspect summary.json; do not silently change seeds')
    print('Validation complete:', args.output)


if __name__ == '__main__':
    main()
