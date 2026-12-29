#!/usr/bin/env python3
"""
Generate rough_terrain.obj and .jpg for rough_terrain.sdf: hills, bumps, rocks and two ditches.

The terrain is defined by height(x, y), so tests can compare a map with the true ground.
Run it again after changing the terrain:  python3 make_rough_terrain.py
"""
import pathlib

import cv2
import numpy as np

X_RANGE = (-6.0, 16.0)
Y_RANGE = (-8.0, 8.0)
STEP = 0.125
PIXELS_PER_METRE = 150
PEBBLES_PER_M2 = 150

# (x1, y1, x2, y2, half width, depth)
DITCHES = (
    (4.2, -6.0, 5.6, 1.0, 0.55, 0.5),
    (-3.5, 5.6, 3.5, 5.2, 0.6, 0.6),
)
# (x, y, radius, height)
ROCKS = (
    (3.9, 2.9, 0.4, 0.7), (-2.3, 1.2, 0.35, 0.6), (2.6, -2.0, 0.35, 0.55), (-1.6, -2.6, 0.5, 0.8),
    (0.6, -4.2, 0.4, 0.6), (7.4, 1.6, 0.6, 0.9), (7.2, -3.0, 0.45, 0.7), (-3.9, 3.0, 0.4, 0.7),
    (1.2, 4.0, 0.3, 0.5), (10.5, -1.0, 0.6, 0.9), (9.5, 4.5, 0.5, 0.8), (-4.4, -1.0, 0.5, 0.8),
)


def smoothstep(low, high, value):
    t = np.clip((value - low) / (high - low), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def height(x, y):
    """Ground height [m]; flat at 0 around the origin, where the rover starts."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    hills = 0.16 * np.sin(0.7 * x + 0.4) * np.cos(0.6 * y) + 0.12 * np.sin(0.45 * x - 0.8 * y)
    bumps = 0.025 * np.sin(5.1 * x + 1.3 * y) * np.sin(4.3 * y - 0.7 * x)
    z = smoothstep(0.7, 2.2, np.hypot(x, y)) * (hills + bumps)
    for x1, y1, x2, y2, half_width, depth in DITCHES:
        dx, dy = x2 - x1, y2 - y1
        t = np.clip(((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
        z = z - depth * np.exp(-(np.hypot(x - x1 - t * dx, y - y1 - t * dy) / half_width) ** 4)
    for rx, ry, radius, tall in ROCKS:
        z = z + tall * np.exp(-(np.hypot(x - rx, y - ry) / radius) ** 4)
    edge = np.minimum.reduce([x - X_RANGE[0], X_RANGE[1] - x, y - Y_RANGE[0], Y_RANGE[1] - y])
    return z + 1.3 * (1.0 - smoothstep(0.0, 1.2, edge))


def texture():
    """Dirt with pebbles; the camera needs visible detail to track its own motion."""
    rng = np.random.default_rng(1)
    columns = round((X_RANGE[1] - X_RANGE[0]) * PIXELS_PER_METRE)
    rows = round((Y_RANGE[1] - Y_RANGE[0]) * PIXELS_PER_METRE)
    shade = np.zeros((rows, columns), np.float32)
    for size, strength in ((0.8, 14.0), (0.2, 12.0), (0.05, 10.0), (0.012, 9.0)):  # [m]
        cells = (int((X_RANGE[1] - X_RANGE[0]) / size), int((Y_RANGE[1] - Y_RANGE[0]) / size))
        noise = rng.normal(0.0, strength, (cells[1], cells[0])).astype(np.float32)
        shade += cv2.resize(noise, (columns, rows), interpolation=cv2.INTER_CUBIC)
    for _ in range(int(columns * rows / PIXELS_PER_METRE ** 2 * PEBBLES_PER_M2)):
        centre = (int(rng.integers(columns)), int(rng.integers(rows)))
        axes = tuple(int(a) for a in rng.integers(1, 5, 2))
        cv2.ellipse(shade, centre, axes, float(rng.uniform(0, 180)), 0, 360,
                    float(rng.uniform(-70, 70)), -1)
    colour = np.array([90, 120, 150], np.float32)  # blue, green, red
    return np.clip(colour * (1.0 + shade[..., None] / 128.0), 0, 255).astype(np.uint8)


def main():
    x = np.arange(X_RANGE[0], X_RANGE[1] + STEP / 2, STEP)
    y = np.arange(Y_RANGE[0], Y_RANGE[1] + STEP / 2, STEP)
    gx, gy = np.meshgrid(x, y, indexing='ij')
    vertices = np.stack([gx, gy, height(gx, gy)], axis=-1)
    uv = np.stack([(gx - x[0]) / (x[-1] - x[0]), (gy - y[0]) / (y[-1] - y[0])], axis=-1)
    slope_x, slope_y = np.gradient(vertices[..., 2], STEP)
    normals = np.stack([-slope_x, -slope_y, np.ones_like(slope_x)], axis=-1)
    normals /= np.linalg.norm(normals, axis=-1, keepdims=True)

    index = np.arange(gx.size).reshape(gx.shape) + 1  # OBJ counts from 1
    a, b, c, d = index[:-1, :-1], index[1:, :-1], index[1:, 1:], index[:-1, 1:]
    triangles = np.concatenate(
        [np.stack([a, b, c], axis=-1), np.stack([a, c, d], axis=-1)]).reshape(-1, 3)

    folder = pathlib.Path(__file__).parent
    with open(folder / 'rough_terrain.obj', 'w') as file:
        file.write('# Made by make_rough_terrain.py\n')
        for tag, values in (('v', vertices), ('vt', uv), ('vn', normals)):
            for row in values.reshape(-1, values.shape[-1]):
                file.write(f'{tag} ' + ' '.join(f'{value:.4f}' for value in row) + '\n')
        for triangle in triangles:
            file.write('f ' + ' '.join(f'{i}/{i}/{i}' for i in triangle) + '\n')
    cv2.imwrite(str(folder / 'rough_terrain.jpg'), texture(), [cv2.IMWRITE_JPEG_QUALITY, 80])
    print(f'{len(triangles)} triangles')


if __name__ == '__main__':
    main()
