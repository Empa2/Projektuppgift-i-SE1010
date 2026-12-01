from dataclasses import dataclass, replace

from axle_equilibrium import AxleEquilibrium
from internal_forces import build_axle_loads, assert_equilibrium
from load_cases import AccelerationCase, BrakingCase, CorneringCase

@dataclass
class AnalysisResult:
    wheel_forces: object
    bearing_forces: object
    loads: list
    speed: float

def analyse_case(case, shaft, name, speed):
    if name == "acceleration":
        wheels = case.wheel_forces(speed)
    else:
        wheels = case.wheel_forces()

    if name == "cornering":
        wheels = replace(
            wheels,
            rear_left_lateral=-abs(wheels.rear_left_lateral),
            rear_right_lateral=-abs(wheels.rear_right_lateral),
        )

    drive_force = wheels.rear_left_longitudinal + wheels.rear_right_longitudinal
    wheel_radius = shaft.wheel_diameter / 2

    motor_torque = 0.0
    brake_force = 0.0

    if name == "braking":
        brake_force = drive_force * wheel_radius / (2 * shaft.brake_radius)
    else:
        motor_torque = -drive_force * wheel_radius

    equilibrium = AxleEquilibrium(shaft)
    bearings = equilibrium.bearing_forces(wheels, brake_force, brake_force)

    loads = build_axle_loads(
        shaft, wheels, bearings,
        motor_torque=motor_torque,
        brake_force_left=brake_force,
        brake_force_right=brake_force,
    )
    assert_equilibrium(loads)
    return AnalysisResult(wheels, bearings, loads, speed)

def build_cases(vehicle, shaft, acceleration_speed=10.0):
    acceleration = AccelerationCase(vehicle, shaft)
    braking = BrakingCase(vehicle, shaft)
    cornering = CorneringCase(vehicle, shaft)

    return {
        "acceleration": analyse_case(acceleration, shaft, "acceleration", acceleration_speed),
        "braking": analyse_case(braking, shaft, "braking", vehicle.max_speed),
        "cornering": analyse_case(cornering, shaft, "cornering", cornering.cornering_speed()),
    }
