import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Mengubah kecepatan roda menjadi kecepatan linear dan angular robot."""
    v = (v_right + v_left) / 2.0
    omega = (v_right - v_left) / wheel_base
    return v, omega


def integrate_pose(
    x: float, y: float, theta: float,
    v: float, omega: float, dt: float
) -> tuple[float, float, float]:
    """Mengintegrasikan pose robot menggunakan model midpoint."""
    theta_mid = theta + omega * dt / 2.0
    x_new = x + v * math.cos(theta_mid) * dt
    y_new = y + v * math.sin(theta_mid) * dt
    theta_new = theta + omega * dt
    return x_new, y_new, theta_new


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan linear dan angular menjadi kecepatan roda kiri dan kanan."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right
