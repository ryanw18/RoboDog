"""Pure geometry for drawing a force arrow out of a cylinder (shaft) and a cone (head).

Gazebo's marker manager has no arrow type in Harmonic, and its cylinder/cone
primitives are centered on their origin and point along their local +z. So an
arrow from p0 along unit vector u with total length L is: a shaft cylinder
centered at p0 + u (L - h)/2 of height L - h, and a cone centered at p0 + u (L - h/2)
of height h, both rotated so +z -> u.
"""
import math


def quat_z_to(u):
    """Unit quaternion (x, y, z, w) rotating +z onto unit vector u."""
    ux, uy, uz = u
    c = max(-1.0, min(1.0, uz))                  # cos(angle) = z . u
    if c < -0.999999:                            # u = -z: any perpendicular axis
        return (1.0, 0.0, 0.0, 0.0)
    ax, ay = -uy, ux                             # z x u = (-uy, ux, 0)
    s = math.sqrt(ax * ax + ay * ay)
    if s < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    half = 0.5 * math.acos(c)
    k = math.sin(half) / s
    return (ax * k, ay * k, 0.0, math.cos(half))


def quat_rotate(q, v):
    """Rotate vector v by unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def quat_mul(a, b):
    """Hamilton product a*b of (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def arrow_parts(p0, vec, head_len=0.06):
    """Shaft and head (center, quaternion, height) for an arrow from p0 along vec.
    Returns None for a (near) zero vector."""
    L = math.sqrt(sum(c * c for c in vec))
    if L < 1e-4:
        return None
    u = tuple(c / L for c in vec)
    h = min(head_len, 0.5 * L)
    q = quat_z_to(u)
    shaft_c = tuple(p + c * (L - h) / 2 for p, c in zip(p0, u))
    head_c = tuple(p + c * (L - h / 2) for p, c in zip(p0, u))
    return {'q': q, 'shaft': (shaft_c, L - h), 'head': (head_c, h)}
