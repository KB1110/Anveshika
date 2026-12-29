import math

from anveshika_terrain.terrain_grid import NO_GO, TerrainGrid, UNKNOWN
import numpy as np
import pytest

CAMERA_HEIGHT = 0.4


def look(ground, x, pitch=0.0, reach=5.0):
    """Points and hits of a small depth camera at x, looking along +x at ground(x, y)."""
    camera = np.array([x, 0.0, float(ground(x, 0.0)) + CAMERA_HEIGHT])
    tilt, pan = np.meshgrid(
        np.radians(np.arange(27, -28, -0.9)) + pitch, np.radians(np.arange(-34, 35, 0.9)),
        indexing='ij')
    ray = np.stack([np.ones_like(pan), np.tan(pan), np.tan(tilt) / np.cos(pan)], axis=-1)
    distance = np.full(pan.shape, reach)
    found = np.zeros(pan.shape, bool)
    for step in np.arange(0.3, reach, 0.02):
        point = camera + step * ray
        under = ~found & (point[..., 2] <= ground(point[..., 0], point[..., 1]))
        distance[under] = step
        found |= under
    return camera + distance[..., None] * ray, found, camera


def drive(ground, stop, start=0.0):
    grid = TerrainGrid(size=16.0)
    for x in np.arange(start, stop, 0.1):
        grid.move_to(x, 0.0)
        grid.add_image(*look(ground, x))
    return grid


def ahead(grid, x1, x2):
    """Highest cost on the rover's path between two places."""
    index, _ = grid.index([(x, y) for x in np.arange(x1, x2, 0.05) for y in (-0.2, 0.0, 0.2)])
    return grid.cost().reshape(-1)[index].max()


def flat(x, y):
    return np.zeros(np.broadcast(x, y).shape)


def slope(degrees):
    return lambda x, y: flat(x, y) + math.tan(math.radians(degrees)) * np.clip(x - 2.0, 0, 1.5)


def ditch(half_width, depth):
    return lambda x, y: flat(x, y) - depth * np.exp(-((x - 4.0) / half_width) ** 4)


def test_flat_ground_is_free():
    cost = drive(flat, 2.0).cost()
    assert set(np.unique(cost)) == {UNKNOWN, 0}


@pytest.mark.parametrize('degrees, low, high', [(15, 0, 0), (30, 35, 65), (45, NO_GO, NO_GO)])
def test_slopes(degrees, low, high):
    assert low <= ahead(drive(slope(degrees), 1.2), 2.3, 2.9) <= high


def test_steep_ditch_is_no_go_well_before_the_edge():
    # Walls of 54 deg; the edge is at 3.45 m and the front wheels are 0.35 m ahead
    assert ahead(drive(ditch(0.55, 0.5), 2.0), 3.3, 3.9) == NO_GO


def test_gentle_ditch_is_expensive_but_passable():
    # Walls of 30 deg
    assert 80 <= ahead(drive(ditch(0.8, 0.3), 2.5), 3.0, 4.0) < NO_GO


def test_drop_without_a_visible_far_side():
    def cliff(x, y):
        return flat(x, y) - 3.0 * (x > 3.0)
    assert ahead(drive(cliff, 1.5), 3.1, 3.5) >= 80


def test_ground_behind_a_rock_is_not_a_drop():
    def rock(x, y):
        return flat(x, y) + 0.3 * np.exp(-(np.hypot(x - 2.5, y) / 0.3) ** 4)
    grid = drive(rock, 1.0)
    assert ahead(grid, 2.1, 2.5) == NO_GO
    assert not np.isfinite(grid.drop_from).any()


def test_a_small_error_in_height_is_not_a_slope():
    grid = drive(flat, 1.0)
    points, hit, camera = look(flat, 1.0)
    grid.add_image(points + [0, 0, 0.05], hit, camera + [0, 0, 0.05])
    assert grid.cost().max() < 20


def test_moving_keeps_what_is_still_inside():
    grid = drive(ditch(0.55, 0.5), 2.0)
    before = ahead(grid, 3.3, 3.9)
    known = (grid.cost() >= 0).sum()
    grid.move_to(3.0, 1.0)
    assert ahead(grid, 3.3, 3.9) == before
    assert (grid.cost() >= 0).sum() == known
    grid.move_to(100.0, 0.0)
    assert (grid.cost() == UNKNOWN).all()


def test_standing_ground_does_not_replace_what_was_seen():
    grid = drive(flat, 1.0)
    grid.add_standing_ground(np.array([[0.05, 0.05, 0.3], [2.05, 0.05, 0.3]]))
    index, _ = grid.index([(0.05, 0.05), (2.05, 0.05)])
    np.testing.assert_allclose(grid.height.reshape(-1)[index], (0.3, 0.0), atol=0.02)
