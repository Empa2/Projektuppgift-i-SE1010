from _collections_abc import Iterable
from dataclasses import dataclass

import numpy as np
from models import BearingForces, ShaftGeometry, WheelForces


@dataclass(frozen=True)
class SectionForces:
    normal: float  # N_x, N
    shear_y: float  # T_y, N
    shear_z: float  # T_z, N
    torsion: float  # M_x, N*m
    bending_y: float  # M_y, N*m
    bending_z: float  # M_z, N*m

    @property
    def resultant_bending(self) -> float:
        return float(np.hypot(self.bending_y, self.bending_z))


@dataclass(frozen=True)
class PointLoad:
    x: float
    force: tuple[float, float, float]  # F_x, F_y, F_z [N]
    moment: tuple[float, float, float]  # M_x, M_y, M_z [N*m]
    label: str = ""


def build_axle_loads(
    shaft: ShaftGeometry,
    wheel_forces: WheelForces,
    bearings: BearingForces,
    *,
    motor_torque: float = 0.0,
    brake_force_left: float = 0.0,
    brake_force_right: float = 0.0,
) -> list[PointLoad]:
    L = float(shaft.track_width)
    bl = float(shaft.bearing_position)
    bb = float(shaft.brake_position)
    rh = float(shaft.wheel_diameter) / 2.0
    rb = float(shaft.brake_radius)

    H_l = float(wheel_forces.rear_left_lateral)
    H_r = float(wheel_forces.rear_right_lateral)
    D_l = float(wheel_forces.rear_left_longitudinal)
    D_r = float(wheel_forces.rear_right_longitudinal)
    V_l = float(wheel_forces.rear_left_vertical)
    V_r = float(wheel_forces.rear_right_vertical)
    B_l = float(brake_force_left)
    B_r = float(brake_force_right)

    return [
        PointLoad(0.0, (H_l, D_l, V_l), (rh * D_l, -rh * H_l, 0.0), "Left wheel"),
        PointLoad(bb, (0.0, B_l, 0.0), (-rb * B_l, 0.0, 0.0), "Left brake disc"),
        PointLoad(
            bl,
            (bearings.left_axial, bearings.left_longitudinal, bearings.left_vertical),
            (0.0, 0.0, 0.0),
            "Bearing A",
        ),
        PointLoad(L / 2.0, (0.0, 0.0, 0.0), (motor_torque, 0.0, 0.0), "Motor"),
        PointLoad(
            L - bl,
            (0.0, bearings.right_longitudinal, bearings.right_vertical),
            (0.0, 0.0, 0.0),
            "Bearing B",
        ),
        PointLoad(L - bb, (0.0, B_r, 0.0), (-rb * B_r, 0.0, 0.0), "Right brake disc"),
        PointLoad(L, (H_r, D_r, V_r), (rh * D_r, -rh * H_r, 0.0), "Right wheel"),
    ]


def calculate_section(x: float, loads: Iterable[PointLoad]) -> SectionForces:
    F = np.zeros(3, dtype=float)
    M = np.zeros(3, dtype=float)
    for load in loads:
        if load.x >= x:
            continue
        f = np.asarray(load.force, dtype=float)
        m = np.asarray(load.moment, dtype=float)
        F += f
        M += m + np.cross((load.x - x, 0.0, 0.0), f)

    N, Ty, Tz = -F
    Mx, My, Mz = -M
    return SectionForces(*(float(v) for v in (N, Ty, Tz, Mx, My, Mz)))


def section_positions(
    shaft: ShaftGeometry, samples_per_interval: int = 60, *, jump_fraction: float = 1e-7
) -> np.ndarray:
    L = float(shaft.track_width)
    bl = float(shaft.bearing_position)
    bb = float(shaft.brake_position)
    knots = [0.0, bb, bl, L / 2, L - bl, L - bb, L]
    result = []
    for a, b in zip(knots[:-1], knots[1:]):
        margin = min((b - a) * jump_fraction, (b - a) / 4)
        result.extend(np.linspace(a + margin, b - margin, samples_per_interval))
    return np.asarray(result)


def calculate_sections(xs: Iterable[float], loads: Iterable[PointLoad]) -> np.ndarray:
    loads = list(loads)
    return np.array(
        [
            [s.normal, s.shear_y, s.shear_z, s.torsion, s.bending_y, s.bending_z]
            for x in xs
            for s in [calculate_section(float(x), loads)]
        ],
        dtype=float,
    )


def equilibrium_residuals(loads: Iterable[PointLoad]) -> dict[str, float]:
    force = np.zeros(3)
    moment = np.zeros(3)
    for load in loads:
        f = np.asarray(load.force, dtype=float)
        force += f
        moment += np.asarray(load.moment, dtype=float)
        moment += np.cross((load.x, 0.0, 0.0), f)
    return dict(
        zip(("Fx", "Fy", "Fz", "Mx", "My", "Mz"), map(float, [*force, *moment]))
    )


def assert_equilibrium(
    loads: Iterable[PointLoad], *, force_atol: float = 1e-7, moment_atol: float = 1e-7
) -> None:
    residuals = equilibrium_residuals(loads)
    values = np.array(list(residuals.values()))
    limits = np.array([force_atol] * 3 + [moment_atol] * 3)
    if not np.all(np.isfinite(values) & (np.abs(values) <= limits)):
        raise AssertionError(
            "Global equilibrium failed; check force and torque SIGNS. "
            f"Residuals: {residuals}"
        )
