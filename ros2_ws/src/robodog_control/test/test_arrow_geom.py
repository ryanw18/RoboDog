import math
import pytest
from robodog_control.arrow_geom import arrow_parts, quat_mul, quat_rotate, quat_z_to


@pytest.mark.parametrize('u', [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, -1),
                               (-0.94, 0.34, 0.0), (0.3, -0.4, 0.866)])
def test_quat_maps_z_onto_u(u):
    n = math.sqrt(sum(c * c for c in u))
    u = tuple(c / n for c in u)
    q = quat_z_to(u)
    assert sum(c * c for c in q) == pytest.approx(1.0)
    assert quat_rotate(q, (0, 0, 1)) == pytest.approx(u, abs=1e-9)


def test_arrow_parts_span_the_vector():
    p0, vec = (1.0, 2.0, 0.75), (-0.3, 0.1, 0.0)
    a = arrow_parts(p0, vec, head_len=0.06)
    L = math.sqrt(0.1)
    (sc, sh), (hc, hh) = a['shaft'], a['head']
    assert sh + hh == pytest.approx(L)
    u = tuple(c / L for c in vec)
    tip = tuple(c + uu * hh / 2 for c, uu in zip(hc, u))
    assert tip == pytest.approx(tuple(p + v for p, v in zip(p0, vec)))
    tail = tuple(c - uu * sh / 2 for c, uu in zip(sc, u))
    assert tail == pytest.approx(p0)
    assert arrow_parts(p0, (0, 0, 0)) is None


def test_quat_mul_composes_yaws():
    qa = (0, 0, math.sin(0.25), math.cos(0.25))      # yaw 0.5
    qb = (0, 0, math.sin(0.5), math.cos(0.5))        # yaw 1.0
    assert quat_rotate(quat_mul(qa, qb), (1, 0, 0)) == pytest.approx((math.cos(1.5), math.sin(1.5), 0))
