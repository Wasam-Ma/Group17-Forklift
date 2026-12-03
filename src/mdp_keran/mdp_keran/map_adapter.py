"""Conservative occupancy pooling, independent of ROS."""
import math
from .core import GridMap


LIVE_PLANNING_MAX_RESOLUTION = 0.25


def prepare_grid(grid, max_cells=2500, occupied_threshold=65, allow_unknown=False,
                 *, max_resolution=None):
    """Keep the origin; aggregate occupied before unknown before free.

    If max_resolution is set, preserve that detail even above the cell budget.
    Partial edge blocks are occupied to prevent plans outside the source map.
    Unknown cells become obstacles unless allow_unknown is explicitly enabled.
    Known-space observation-goal exploration also keeps unknown cells blocked.
    """
    if isinstance(max_cells, bool) or not isinstance(max_cells, int) or max_cells < 1:
        raise ValueError('max_cells must be a positive integer')
    if not isinstance(occupied_threshold, int) or not 1 <= occupied_threshold <= 100:
        raise ValueError('occupied_threshold must be in [1, 100]')
    factor = max(1, math.ceil(math.sqrt(grid.width * grid.height / max_cells)))
    while math.ceil(grid.width / factor) * math.ceil(grid.height / factor) > max_cells:
        factor += 1
    if max_resolution is not None:
        max_factor = max(1, math.floor(max_resolution / grid.resolution + 1e-6))
        factor = min(factor, max_factor)
    rows = []
    for y in range(0, grid.height, factor):
        row = []
        for x in range(0, grid.width, factor):
            cells = [grid.rows[j][i]
                     for j in range(y, min(y + factor, grid.height))
                     for i in range(x, min(x + factor, grid.width))]
            if len(cells) != factor * factor or any(v >= occupied_threshold for v in cells):
                value = 100
            elif -1 in cells:
                value = -1 if allow_unknown else 100
            else:
                value = max(cells)
            row.append(value)
        rows.append(row)
    return GridMap(rows, grid.resolution * factor, grid.origin, grid.origin_yaw), factor
