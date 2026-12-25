"""Circular test zones centered on the LiDAR, with radii in metres."""

from math import cos, pi, sin, tau


DANGER_RADIUS_M = 0.50
WARNING_RADIUS_M = 1.00
VERTEX_COUNT = 48


def circle_boundary(radius):
    # Put the polygon edges tangent to the circle so the zone covers the full radius.
    vertex_radius = radius / cos(pi / VERTEX_COUNT)
    angles = (tau * (index + 0.5) / VERTEX_COUNT for index in range(VERTEX_COUNT))
    return [(vertex_radius * cos(angle), vertex_radius * sin(angle)) for angle in angles]


def define_zones():
    """Return the Danger and Warning boundaries as ordered (x, y) vertices."""
    return circle_boundary(DANGER_RADIUS_M), circle_boundary(WARNING_RADIUS_M)
