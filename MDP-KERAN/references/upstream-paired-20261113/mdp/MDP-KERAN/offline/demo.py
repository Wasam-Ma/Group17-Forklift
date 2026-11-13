"""Run a standalone planning, replanning, and stochastic evaluation example."""

from mdp_planner import Config, GridMap, MDPPlanner


def display(grid, result, start, goal):
    path = set(result.path)
    for y in reversed(range(grid.height)):
        line = []
        for x in range(grid.width):
            cell = (x, y)
            symbol = "#" if grid.rows[y][x] >= 65 else "?" if grid.rows[y][x] == -1 else "."
            if cell in path:
                symbol = "*"
            if cell == start:
                symbol = "S"
            if cell == goal:
                symbol = "G"
            line.append(symbol)
        print(" ".join(line))
    print("Status:", result.status, "Iterations:", result.iterations,
          "Bellman residual:", format(result.residual, ".3g"))


def main():
    rows = [[0] * 14 for _ in range(10)]
    for y in range(2, 7):
        rows[y][7] = 100
    for y in range(6, 9):
        for x in range(2, 6):
            rows[y][x] = -1
    start, goal = (2, 4), (11, 4)
    planner = MDPPlanner(GridMap(rows, resolution=0.5), Config(proximity_radius=1.0))
    result = planner.plan(start, goal)
    print("INITIAL MAP")
    display(planner.grid, result, start, goal)
    if result.status != "success":
        raise RuntimeError("Initial planning failed: " + result.status)
    print("World waypoints:", result.waypoints)
    runs = [planner.simulate(result, start, goal, seed=i) for i in range(20)]
    print("Sampled policy successes:", sum(r["status"] == "success" for r in runs), "/ 20")
    print("Collision attempts:", sum(r["collision_attempts"] for r in runs))
    # Inject a newly observed obstacle on the nominal route.
    new_obstacle = result.path[len(result.path) // 2]
    rows[new_obstacle[1]][new_obstacle[0]] = 100
    planner.update_map(GridMap(rows, resolution=0.5))
    replanned = planner.plan(start, goal)
    print("\nUPDATED MAP; new obstacle:", new_obstacle)
    display(planner.grid, replanned, start, goal)
    if replanned.status != "success":
        raise RuntimeError("Replanning failed: " + replanned.status)


if __name__ == "__main__":
    main()
