"""Utilitas geometri (radian, meter)."""
import numpy as np


def wrap_angle(a):
    """Bungkus sudut ke [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rotate(x, y, theta):
    c, s = np.cos(theta), np.sin(theta)
    return c * x - s * y, s * x + c * y


def to_world(px, py, x, y, theta):
    """Titik lokal kendaraan (px, py) ke kerangka peta untuk pose (x, y, theta)."""
    rx, ry = rotate(px, py, theta)
    return x + rx, y + ry
