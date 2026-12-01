import math
import pytest

from constants import G, AIR_DENSITY
from load_cases import AccelerationCase, BrakingCase, CorneringCase


def test_acceleration_force(vehicle, shaft):
    case = AccelerationCase(vehicle, shaft)
    speed = 10.0
    drag = 0.5 * AIR_DENSITY * vehicle.drag_coefficient * vehicle.frontal_area * speed**2
    drive = vehicle.mass * vehicle.acceleration + drag

    assert case.air_drag(speed) == pytest.approx(drag)
    assert case.drive_force(speed) == pytest.approx(drive)
    assert case.motor_torque(speed) == pytest.approx(drive * shaft.wheel_diameter / 2)
    assert case.sprocket_force(speed) == pytest.approx(
        case.motor_torque(speed) / shaft.sprocket_radius
    )


def test_acceleration_wheels(vehicle, shaft):
    case = AccelerationCase(vehicle, shaft)
    wheels = case.wheel_forces(10.0)
    drive = case.drive_force(10.0)

    vertical = (
        wheels.front_left_vertical + wheels.front_right_vertical
        + wheels.rear_left_vertical + wheels.rear_right_vertical
    )
    assert vertical == pytest.approx(vehicle.mass * G)
    assert wheels.rear_left_longitudinal + wheels.rear_right_longitudinal == pytest.approx(drive)
    assert wheels.rear_left_vertical == pytest.approx(wheels.rear_right_vertical)


def test_braking_force_and_torques(vehicle, shaft):
    case = BrakingCase(vehicle, shaft)
    braking = vehicle.mass * vehicle.deceleration - case.air_drag()

    assert case.braking_force() == pytest.approx(braking)
    assert case.brake_torque() == pytest.approx(braking * shaft.wheel_diameter / 2)
    assert case.brake_disc_torque() == pytest.approx(case.brake_torque() / 2)
    assert case.brake_disc_force() == pytest.approx(case.brake_disc_torque() / shaft.brake_radius)


def test_braking_wheels(vehicle, shaft):
    wheels = BrakingCase(vehicle, shaft).wheel_forces()
    total_vertical = sum((wheels.front_left_vertical, wheels.front_right_vertical,
                          wheels.rear_left_vertical, wheels.rear_right_vertical))
    assert total_vertical == pytest.approx(vehicle.mass * G)
    assert wheels.rear_left_longitudinal < 0
    assert wheels.rear_left_longitudinal == pytest.approx(wheels.rear_right_longitudinal)


def test_cornering_speed_and_distribution(vehicle, shaft):
    case = CorneringCase(vehicle, shaft)
    speed = case.cornering_speed()
    wheels = case.wheel_forces()

    assert speed <= vehicle.max_speed
    assert case.lateral_force() == pytest.approx(vehicle.mass * speed**2 / vehicle.corner_radius)
    assert wheels.rear_left_vertical >= -1e-8
    assert wheels.front_left_vertical >= -1e-8
    assert wheels.rear_right_vertical >= 0

    total_vertical = sum((wheels.front_left_vertical, wheels.front_right_vertical,
                          wheels.rear_left_vertical, wheels.rear_right_vertical))
    assert total_vertical == pytest.approx(vehicle.mass * G)

    total_lateral = sum((wheels.front_left_lateral, wheels.front_right_lateral,
                         wheels.rear_left_lateral, wheels.rear_right_lateral))
    assert total_lateral == pytest.approx(case.lateral_force())


def test_cornering_load_acts_in_axle_x_direction(cases):
    wheels = cases["cornering"].wheel_forces
    assert wheels.rear_left_lateral <= 0
    assert wheels.rear_right_lateral <= 0
