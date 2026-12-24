import math

import pytest

from diffdrive.kinematics import forward, integrate_pose


def test_maju_lurus():
    v, omega = forward(1.0, 1.0, 0.5)
    assert v == pytest.approx(1.0)
    assert omega == pytest.approx(0.0)


def test_putar_di_tempat():
    v, omega = forward(-1.0, 1.0, 0.5)
    assert v == pytest.approx(0.0)
    assert omega == pytest.approx(4.0)


def test_integrasi_seperempat_lingkaran():
    x, y, theta = integrate_pose(0, 0, 0, 1, math.pi / 2, 1)
    assert x == pytest.approx(math.sqrt(0.5))
    assert y == pytest.approx(math.sqrt(0.5))
    assert theta == pytest.approx(math.pi / 2)


def test_inverse_kebalikan_forward():
    from diffdrive.kinematics import inverse

    wheel_base = 0.5
    vl, vr = inverse(0.4, 0.8, wheel_base)
    v, w = forward(vl, vr, wheel_base)

    assert v == pytest.approx(0.4)
    assert w == pytest.approx(0.8)


def test_saturate_mempertahankan_arah_belok():
    from diffdrive.kinematics import saturate

    left, right = saturate(4.0, 2.0, 2.0)

    assert left == pytest.approx(2.0)
    assert right == pytest.approx(1.0)


def test_saturate_tidak_mengubah_kecepatan_di_bawah_batas():
    from diffdrive.kinematics import saturate

    left, right = saturate(1.0, -1.0, 2.0)

    assert left == pytest.approx(1.0)
    assert right == pytest.approx(-1.0)
