"""
Kinematics of the rover's three drive modes.

differential: wheels stay straight, and the rover turns by skidding
ackermann:    front and back wheels turn in opposite directions
omni:         all wheels turn in the same direction, and the body does not rotate

In ackermann and omni, a pure rotation turns the wheels into an X and spins in place.
Twists are (vx, vy, wz) in the body frame.
"""
import math

import numpy as np

# Wheel order used throughout
WHEELS = ('front_left', 'back_left', 'front_right', 'back_right')

DIFFERENTIAL = 'differential'
ACKERMANN = 'ackermann'
OMNI = 'omni'
MODES = (ACKERMANN, OMNI, DIFFERENTIAL)  # in order of preference

STEER_LIMIT = math.pi / 2
STOPPED = 1e-6


def wrap(angle):
    """Wrap to [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class DriveKinematics:

    def __init__(self, wheelbase, track, max_ackermann_steer, skid_factor):
        x, y = wheelbase / 2, track / 2
        self.positions = np.array([[x, y], [-x, y], [x, -y], [-x, -y]])
        rows = []
        for px, py in self.positions:
            rows += [[1.0, 0.0, -py], [0.0, 1.0, px]]
        self.matrix = np.array(rows)
        self.inverse = np.linalg.pinv(self.matrix)
        self.skid_arm = self.positions[:, 1] * skid_factor
        # Tightest ackermann turn: the inner wheels are the first to reach the limit
        self.min_radius = y + x / math.tan(max_ackermann_steer)

    def is_spin(self, mode, twist):
        """Whether this command means spinning in place with the wheels in an X."""
        if mode == DIFFERENTIAL:
            return False
        linear = math.hypot(twist[0], twist[1]) if mode == OMNI else abs(twist[0])
        return linear < STOPPED and abs(twist[2]) >= STOPPED

    def shape(self, mode, spin, twist):
        """Drop whatever part of the twist the mode cannot do."""
        vx, vy, wz = twist
        if mode == DIFFERENTIAL:
            return np.array([vx, 0.0, wz])
        if spin:
            return np.array([0.0, 0.0, wz])
        if mode == ACKERMANN:
            most = abs(vx) / self.min_radius
            return np.array([vx, 0.0, np.clip(wz, -most, most)])
        return np.array([vx, vy, 0.0])

    def limit(self, mode, twist, max_wheel_speed):
        """Scale the twist down so no wheel is too fast, keeping the path's shape."""
        if mode == DIFFERENTIAL:
            fastest = np.abs(twist[0] - self.skid_arm * twist[2]).max()
        else:
            fastest = np.linalg.norm((self.matrix @ twist).reshape(4, 2), axis=1).max()
        return twist * min(1.0, max_wheel_speed / fastest) if fastest > 0.0 else twist

    def wheel_commands(self, mode, twist, current_angles):
        """Return (steering angles, ground speeds) for a twist that shape() allows."""
        if mode == DIFFERENTIAL:
            return np.zeros(4), twist[0] - self.skid_arm * twist[2]
        if np.abs(twist).max() < STOPPED:
            return np.array(current_angles, dtype=float), np.zeros(4)

        velocities = (self.matrix @ twist).reshape(4, 2)
        speeds = np.linalg.norm(velocities, axis=1)
        forward = np.arctan2(velocities[:, 1], velocities[:, 0])
        # A wheel can also point the opposite way and roll backwards
        backward = wrap(forward + math.pi)
        if abs(twist[2]) < STOPPED:
            # Moving without rotation: treat all wheels alike so they stay parallel
            candidates = [(forward, speeds), (backward, -speeds)]
            allowed = [c for c in candidates if np.abs(c[0]).max() <= STEER_LIMIT + 1e-6]
            angles, speeds = min(
                allowed, key=lambda c: round(np.abs(c[0] - current_angles).max(), 3))
        else:
            reverse = np.abs(forward) > STEER_LIMIT
            angles = np.where(reverse, backward, forward)
            speeds = np.where(reverse, -speeds, speeds)
        return np.clip(angles, -STEER_LIMIT, STEER_LIMIT), speeds

    def body_motion(self, mode, angles, distances):
        """Return the (dx, dy, dyaw) that the wheels' rolling adds up to."""
        if mode == DIFFERENTIAL:
            turn = -(distances @ self.skid_arm) / (self.skid_arm @ self.skid_arm)
            return np.array([distances.mean(), 0.0, turn])
        vectors = np.column_stack((distances * np.cos(angles), distances * np.sin(angles)))
        return self.inverse @ vectors.ravel()


def integrate(pose, motion):
    """Advance (x, y, yaw) by a small body-frame motion."""
    x, y, yaw = pose
    dx, dy, dyaw = motion
    mid = yaw + dyaw / 2
    return np.array([
        x + dx * math.cos(mid) - dy * math.sin(mid),
        y + dx * math.sin(mid) + dy * math.cos(mid),
        wrap(yaw + dyaw),
    ])
