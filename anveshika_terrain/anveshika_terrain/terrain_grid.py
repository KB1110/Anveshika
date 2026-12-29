"""Height grid around the rover, and how hard each part of it is to drive over."""
import math

import numpy as np
from scipy import ndimage

UNKNOWN = -1
NO_GO = 100
APPROACH = 0.6  # [m], how far in front of hidden ground to look for its level


def disc(radius):
    """Offsets of the cells within a radius [cells], as a mask."""
    n = int(radius)
    y, x = np.mgrid[-n:n + 1, -n:n + 1]
    return x * x + y * y <= radius * radius


class TerrainGrid:
    """
    A square grid that follows the rover. Arrays are indexed [y, x], as in OccupancyGrid.

    Every cell holds the measured ground height. For ground that was never seen it holds the
    lowest camera ray that passed over it. If a ray came down lower than the ground in front
    of the hidden part, the cell is a drop, and holds the level of that ground. Behind a rock
    rays do not come down that low.
    """

    def __init__(self, size=20.0, resolution=0.1, free_slope=20.0, max_slope=40.0,
                 slope_radius=0.2, min_drop=0.1, wall_distance=1.0, hidden_cost=80,
                 smoothing=0.4):
        self.resolution = resolution
        self.cells = int(round(size / resolution))
        self.free_slope = math.radians(free_slope)
        self.max_slope = math.radians(max_slope)
        self.slope_disc = disc(slope_radius / resolution)
        self.wall_disc = disc(wall_distance / resolution)
        self.min_drop = min_drop
        self.hidden_cost = hidden_cost
        self.smoothing = smoothing
        self.corner = np.zeros(2, int)  # cell number of [0, 0] in the map
        shape = (self.cells, self.cells)
        self.height = np.full(shape, np.nan)
        self.ray = np.full(shape, np.inf)
        self.drop_from = np.full(shape, np.nan)

    @property
    def origin(self):
        return self.corner * self.resolution

    def move_to(self, x, y):
        """Centre the grid on the rover, keeping what is still inside."""
        corner = np.floor(np.array([x, y]) / self.resolution).astype(int) - self.cells // 2
        shift = corner - self.corner
        if not shift.any():
            return
        self.corner = corner
        for array, empty in ((self.height, np.nan), (self.ray, np.inf), (self.drop_from, np.nan)):
            old = array.copy()
            array[:] = empty
            if (np.abs(shift) >= self.cells).any():
                continue
            to, source = zip(*(
                (slice(max(-s, 0), self.cells - max(s, 0)),
                 slice(max(s, 0), self.cells - max(-s, 0))) for s in shift[::-1]))
            array[to] = old[source]

    def index(self, xy):
        """Flat cell index of each point, and which points are inside the grid."""
        cell = np.floor(np.asarray(xy) / self.resolution).astype(int) - self.corner
        inside = ((cell >= 0) & (cell < self.cells)).all(axis=-1)
        cell = cell[inside]
        return cell[:, 1] * self.cells + cell[:, 0], inside

    def add_standing_ground(self, points):
        """Fill in the ground under the rover, which the camera has not seen at the start."""
        index, inside = self.index(points[:, :2])
        height = self.height.reshape(-1)
        new = np.isnan(height[index])
        height[index[new]] = points[inside][new, 2]

    def add_image(self, points, hit, camera):
        """
        Add a depth image.

        points: (rows, columns, 3) in the map frame, top row first; NaN where unusable.
        hit: False where the ray ended at the range limit without reaching anything.
        """
        usable = np.isfinite(points[..., 0])
        self._add_heights(points[usable & hit])
        self._add_rays(points[::-1], usable[::-1], camera)

    def _add_heights(self, points):
        index, inside = self.index(points[:, :2])
        count = np.bincount(index, minlength=self.height.size)
        total = np.bincount(index, points[inside, 2], minlength=self.height.size)
        seen = np.flatnonzero(count)
        new = total[seen] / count[seen]
        height = self.height.reshape(-1)
        old = height[seen]
        height[seen] = np.where(np.isnan(old), new, old + self.smoothing * (new - old))

    def _add_rays(self, points, usable, camera):
        """Update the cells between the ground that one row sees and the next row's."""
        offset = points - camera
        reach = np.where(usable, np.hypot(offset[..., 0], offset[..., 1]), 0.0)
        before = np.maximum.accumulate(reach, axis=0)
        before = np.vstack([np.zeros_like(before[:1]), before[:-1]])
        # Rays going up say nothing useful about the ground
        gap = usable & (before > 0) & (offset[..., 2] < 0) & (reach - before > self.resolution)
        reach, before, offset = reach[gap], before[gap], offset[gap]
        steps = np.floor((reach - before) / (0.5 * self.resolution)).astype(int)
        ray = np.repeat(np.arange(len(steps)), steps)
        step = np.arange(len(ray)) - np.repeat(np.cumsum(steps) - steps, steps)
        along = (before[ray] + step * 0.5 * self.resolution) / reach[ray]
        passed = camera + along[:, None] * offset[ray]
        index, inside = self.index(passed[:, :2])
        np.minimum.at(self.ray.reshape(-1), index, passed[inside, 2])

        # Lowest ground in front of the hidden part
        back = np.arange(0.0, APPROACH, self.resolution)
        front = camera + ((before[:, None] - back) / reach[:, None])[..., None] * offset[:, None]
        cell, valid = self.index(front[..., :2].reshape(-1, 2))
        ground = np.full(valid.shape, np.inf)
        ground[valid] = np.nan_to_num(self.height.reshape(-1)[cell], nan=np.inf)
        ground = ground.reshape(front.shape[:2]).min(axis=1)
        drops = np.isfinite(ground) & (ground - (camera[2] + offset[:, 2]) > self.min_drop)
        ray = ray[inside]
        drop_from = self.drop_from.reshape(-1)
        drop_from[index] = np.nan
        drop_from[index[drops[ray]]] = ground[ray[drops[ray]]]

    def slopes(self):
        """Steepest slope [rad] of the plane fitted to the ground around each seen cell."""
        n = self.slope_disc.shape[0] // 2
        y, x = np.mgrid[-n:n + 1, -n:n + 1] * self.resolution
        seen = np.isfinite(self.height)
        z = np.where(seen, self.height, 0.0)

        def around(values, weight=1.0):
            return ndimage.correlate(
                values, self.slope_disc * np.asarray(weight, float), mode='constant')

        seen_f = seen.astype(float)
        count = around(seen_f)
        with np.errstate(invalid='ignore', divide='ignore'):
            mx, my, mz = around(seen_f, x) / count, around(seen_f, y) / count, around(z) / count
            xx = around(seen_f, x * x) / count - mx * mx
            yy = around(seen_f, y * y) / count - my * my
            xy = around(seen_f, x * y) / count - mx * my
            xz = around(z, x) / count - mx * mz
            yz = around(z, y) / count - my * mz
            det = xx * yy - xy * xy
            slope = np.arctan(np.hypot(yy * xz - xy * yz, xx * yz - xy * xz) / det)
        # Too few cells, or all in a line, do not define a plane
        enough = seen & (count >= 6) & (det > 0.1 * self.resolution ** 4)
        return np.where(enough, slope, np.nan)

    def cost(self):
        """Return 0 (easy) to 100 (no-go) for each cell, or -1 where nothing is known."""
        slope = self.slopes()
        cost = np.full(slope.shape, UNKNOWN, np.int8)
        known = np.isfinite(slope)
        part = (slope[known] - self.free_slope) / (self.max_slope - self.free_slope)
        cost[known] = np.where(part >= 1.0, NO_GO, np.clip(part, 0.0, 0.99) * 100)
        # The near side of a ditch is out of sight. Assume it is as steep as the far side,
        # which is seen below the level of the ground in front
        hidden = np.isfinite(self.drop_from) & np.isnan(self.height)
        wall = ndimage.minimum_filter(
            np.where(cost == NO_GO, self.height, np.inf), footprint=self.wall_disc)
        steep = wall < self.drop_from
        cost[hidden] = np.where(steep[hidden], NO_GO, self.hidden_cost)
        return cost
