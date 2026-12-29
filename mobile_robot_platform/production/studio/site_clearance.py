"""Distances in the surveyed 2-D map, independent of USD and draft keepouts."""
from functools import lru_cache

import numpy as np
import shapely as geo

from vehicle_core.course import require
from .passage import _flood


@lru_cache(maxsize=2)
def _machines(data, width, height, resolution, origin, seeds):
    """The occupied cells of the eight-connected component at each measured base."""
    cells = (np.frombuffer(data, dtype=np.uint8).reshape(height, width) == 101).view(np.uint8)
    machines = []
    for x, y in seeds:
        require(cells[y, x] == 1, '现场机台底座缺失或彼此连通，无法区分机台')
        _flood(cells, (x, y))
        # Union full horizontal runs of closed cells. Use the same integer edge
        # for neighbouring rows so no seams open up through rounding.
        mask = cells == 2
        rows, edges = np.nonzero(np.diff(np.pad(mask, ((0, 0), (1, 1))), axis=1))
        y0 = rows[::2]
        runs = geo.box(origin[0] + edges[::2]*resolution, origin[1] + y0*resolution,
                       origin[0] + edges[1::2]*resolution, origin[1] + (y0+1)*resolution)
        machines.append(geo.simplify(geo.union_all(runs), 0.))
        cells[mask] = 0
    return tuple(machines)


def machines(grid, bases):
    seeds = tuple(grid.coordinates(x, 8.4) for x in bases)
    return _machines(bytes(grid.data), grid.width, grid.height, grid.resolution,
                     tuple(grid.origin[:2]), seeds)


def _envelope_polygons(model, poses):
    corners = np.asarray(model.footprint) - [model.center_x, model.center_y]
    x, y, yaw = np.asarray(poses).T
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    u, v = corners.T
    vertices = np.stack((x[:, None] + c*u - s*v, y[:, None] + s*u + c*v), axis=-1)
    return geo.polygons(vertices)


def machine_gaps(machine, model, poses):
    """Euclidean edge distance from unpadded envelopes at centre poses, in metres."""
    return geo.distance(_envelope_polygons(model, poses), machine)


def machine_v_contacts(machine, model, poses):
    """Front (+x) and nearer lateral edge of the actual travel envelope, in m."""
    # Model.footprint starts at the rear right and runs counterclockwise.
    vertices = geo.get_coordinates(_envelope_polygons(model, poses)).reshape(-1, 5, 2)
    edges = geo.linestrings(np.stack((vertices[:, :3], vertices[:, 1:4]), axis=2))
    gaps = geo.distance(edges, machine)
    return np.column_stack((gaps[:, 1], np.minimum(gaps[:, 0], gaps[:, 2])))
