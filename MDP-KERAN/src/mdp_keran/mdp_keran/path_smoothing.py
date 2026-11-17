"""Conservative shortcuts through an already inflated planning grid."""
import math


def _intersects(a, b, x, y):
    """Closed segment/closed unit square slab test, including corner touches."""
    lower, upper = 0., 1.
    for p, q, lo, hi in ((a[0], b[0], x, x+1), (a[1], b[1], y, y+1)):
        delta = q-p
        if abs(delta) < 1e-14:
            if p < lo-1e-10 or p > hi+1e-10:
                return False
        else:
            first, last = sorted(((lo-p)/delta, (hi-p)/delta))
            lower, upper = max(lower, first), min(upper, last)
            if lower > upper+1e-10:
                return False
    return True


def known_line_of_sight(grid, blocked, start, finish):
    """Every planning cell touched by the segment must be unblocked.

    The caller inflates occupied cell *squares* by the physical navigation
    radius plus half a planning-cell diagonal. This guarantees clearance at
    every point in each unblocked cell, including arbitrary start connectors.
    """
    if any(not math.isfinite(v) for p in (start, finish) for v in p):
        return False
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    def local(p):
        x, y = p[0]-grid.origin[0], p[1]-grid.origin[1]
        return ((c*x+s*y)/grid.resolution, (-s*x+c*y)/grid.resolution)
    a, b = local(start), local(finish)
    if any(not (0 <= p[0] < grid.width and 0 <= p[1] < grid.height) for p in (a, b)):
        return False
    xmin, xmax = max(0, math.floor(min(a[0], b[0]))-1), min(grid.width-1, math.floor(max(a[0], b[0])))
    ymin, ymax = max(0, math.floor(min(a[1], b[1]))-1), min(grid.height-1, math.floor(max(a[1], b[1])))
    for y in range(ymin, ymax+1):
        for x in range(xmin, xmax+1):
            if (x, y) in blocked and _intersects(a, b, x, y):
                return False
    return True


def safe_waypoints(grid, blocked, start, points):
    """Greedily remove grid stair-steps; retain the exact final endpoint."""
    if not points:
        raise ValueError('A nonempty solved route is required')
    anchor, cursor, output = tuple(start), 0, []
    while cursor < len(points):
        selected = next((j for j in range(len(points)-1, cursor-1, -1)
                         if known_line_of_sight(grid, blocked, anchor, points[j])), None)
        if selected is None:
            raise ValueError('No clear connector through the inflated known grid')
        anchor = tuple(points[selected])
        output.append(anchor)
        cursor = selected+1
    return output
