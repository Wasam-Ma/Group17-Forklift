"""Conservative search coverage for small, fully mapped enclosed regions."""
import math


def region_cell_key(point):
    return tuple(math.floor(v / .25) for v in point)


def enclosed_region(grid, start):
    if grid.rows[start[1]][start[0]] != 0:
        return None
    interior = {start}
    boundary = set()
    pending = [start]
    cell_limit = max(1, math.ceil(30.0 / grid.resolution**2))
    while pending:
        x, y = pending.pop()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cell = x+dx, y+dy
            if not grid.contains(cell):
                return None
            if cell in interior or cell in boundary:
                continue
            value = grid.rows[cell[1]][cell[0]]
            if value >= 65:
                boundary.add(cell)
            elif value != 0:
                return None
            else:
                interior.add(cell)
                if len(interior) > cell_limit:
                    return None
                pending.append(cell)
    return interior, boundary


def still_enclosed(grid, walls):
    for point in walls:
        try:
            x, y = grid.world_to_cell(*point)
        except ValueError:
            return False
        if grid.rows[y][x] < 65:
            return False
    return True


def record_visible_cells(grid, camera, centers, observed):
    p, q = camera.translation, camera.rotation
    # The camera's optical +Z axis is its look direction.
    heading = math.atan2(2*(q.y*q.z-q.w*q.x), 2*(q.x*q.z+q.w*q.y))
    for key, (x, y) in centers.items():
        if key in observed:
            continue
        dx, dy = x-p.x, y-p.y
        distance = math.hypot(dx, dy)
        delta = math.atan2(dy, dx)-heading
        if not .30 <= distance <= 3.0 or abs(math.atan2(math.sin(delta), math.cos(delta))) > math.radians(35):
            continue
        steps = math.ceil(2*distance/grid.resolution)
        try:
            for k in range(1, steps+1):
                ix, iy = grid.world_to_cell(p.x+k*dx/steps, p.y+k*dy/steps)
                if grid.rows[iy][ix] != 0:
                    break
            else:
                observed.add(key)
        except ValueError:
            continue


def camera_view_cells(grid, point, heading):
    """Sample visible space up to 3 m, stopping each ray at nonfree cells."""
    seen = set()
    for offset in (-.60, -.40, -.20, 0., .20, .40, .60):
        angle = heading + offset
        dx, dy = math.cos(angle), math.sin(angle)
        for step in range(1, 25):
            sample = (point[0]+step*.125*dx, point[1]+step*.125*dy)
            try:
                x, y = grid.world_to_cell(*sample)
            except ValueError:
                break
            value = grid.rows[y][x]
            if value > 0:
                break
            seen.add(region_cell_key(sample))
            if value == -1:
                break
    return seen


def covered_dead_end(grid, goal, heading, observed):
    """Check for a small, fully observed pocket with only a rear exit."""
    if region_cell_key(goal) not in observed:
        return False
    try:
        start = grid.world_to_cell(*goal)
    except ValueError:
        return False
    if grid.rows[start[1]][start[0]] != 0:
        return False
    c, s = math.cos(heading), math.sin(heading)
    interior = {start}
    pending = [start]
    wall_seen = False
    limit = math.ceil(30.0 / grid.resolution**2)
    while pending:
        x, y = pending.pop()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cell = (x+dx, y+dy)
            if cell in interior:
                continue
            if not grid.contains(cell):
                return False
            px, py = grid.cell_to_world(cell)
            if c*(px-goal[0])+s*(py-goal[1]) < -.50:
                continue
            value = grid.rows[cell[1]][cell[0]]
            if value >= 65:
                wall_seen = True
                continue
            if value != 0 or region_cell_key((px, py)) not in observed:
                return False
            interior.add(cell)
            if len(interior) > limit:
                return False
            pending.append(cell)
    return wall_seen


def travel_cell(point):
    return tuple(math.floor(value) for value in point)
