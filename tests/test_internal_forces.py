import numpy as np
import pytest

from internal_forces import calculate_section, calculate_sections, section_positions


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_first_interval_hand_calculation(shaft, cases, name):
    wheels = cases[name].wheel_forces
    loads = cases[name].loads
    x = shaft.brake_position / 2
    radius = shaft.wheel_diameter / 2

    H = wheels.rear_left_lateral
    D = wheels.rear_left_longitudinal
    V = wheels.rear_left_vertical

    section = calculate_section(x, loads)
    assert section.normal == pytest.approx(-H)
    assert section.shear_y == pytest.approx(-D)
    assert section.shear_z == pytest.approx(-V)
    assert section.torsion == pytest.approx(-radius * D)
    assert section.bending_y == pytest.approx(radius * H - x * V)
    assert section.bending_z == pytest.approx(x * D)


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_moment_derivatives(shaft, cases, name):
    loads = cases[name].loads
    L = shaft.track_width
    bb = shaft.brake_position
    bl = shaft.bearing_position
    knots = [0, bb, bl, L/2, L-bl, L-bb, L]

    for left, right in zip(knots[:-1], knots[1:]):
        center = (left + right) / 2
        h = 1e-6
        previous = calculate_section(center-h, loads)
        following = calculate_section(center+h, loads)
        current = calculate_section(center, loads)

        my_derivative = (following.bending_y - previous.bending_y) / (2*h)
        mz_derivative = (following.bending_z - previous.bending_z) / (2*h)
        assert my_derivative == pytest.approx(current.shear_z, abs=1e-6)
        assert mz_derivative == pytest.approx(-current.shear_y, abs=1e-6)


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_section_is_zero_after_axle(shaft, cases, name):
    section = calculate_section(shaft.track_width + 1e-6, cases[name].loads)
    actual = [section.normal, section.shear_y, section.shear_z,
              section.torsion, section.bending_y, section.bending_z]
    assert np.allclose(actual, 0, atol=1e-8)


def test_motor_creates_torsion_jump(shaft, cases):
    loads = cases["acceleration"].loads
    x = shaft.track_width / 2
    before = calculate_section(x-1e-6, loads)
    after = calculate_section(x+1e-6, loads)
    motor = next(load for load in loads if load.label == "Motor")

    assert after.torsion - before.torsion == pytest.approx(-motor.moment[0])


def test_section_array_has_six_columns(shaft, cases):
    xs = section_positions(shaft, samples_per_interval=12)
    actual = calculate_sections(xs, cases["braking"].loads)
    assert actual.shape == (72, 6)
    assert np.isfinite(actual).all()
    assert np.all(np.diff(xs) > 0)


def test_bending_resultant():
    from internal_forces import SectionForces
    section = SectionForces(0, 0, 0, 0, 3, 4)
    assert section.resultant_bending == pytest.approx(5)
