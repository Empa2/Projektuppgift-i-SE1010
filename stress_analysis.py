from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Mapping

import numpy as np
from internal_forces import (
    PointLoad,
    SectionForces,
    calculate_section,
    section_positions,
)
from models import StressFactors

@dataclass(frozen=True)
class StressState:
    x: float
    diameter: float
    axial_normal: float  # signed N/A [Pa], nominal
    bending_normal: float  # max positive bending amplitude [Pa], nominal
    torsional_shear: float  # absolute |Mx|/Wt [Pa], nominal
    equivalent_von_mises: float  # worst surface value with provided K factors [Pa]
    sigma_surface_plus: float  # Kt_a*N/A + Kt_b*Mb/W [Pa]
    sigma_surface_minus: float  # Kt_a*N/A - Kt_b*Mb/W [Pa]

    @property
    def equivalent_mpa(self) -> float:
        return self.equivalent_von_mises / 1e6

@dataclass(frozen=True)
class CriticalStress:
    case: str
    state: StressState
    safety_factor_yield: float  # Re/sigma_VM, inf for zero load

def _diameters(shaft, main_diameter: float | None, end_ratio: float):
    D = float(shaft.shaft_diameter if main_diameter is None else main_diameter)
    return D, D * end_ratio

def local_diameter(
    shaft, x: float, *, main_diameter: float | None = None, end_ratio: float = 0.6
) -> float:
    L = float(shaft.track_width)
    bl = float(shaft.bearing_position)
    D, d = _diameters(shaft, main_diameter, end_ratio)
    return D if bl <= x < (L - bl) else d

def stress_at_section(
    section: SectionForces,
    *,
    x: float,
    diameter: float,
    factors: StressFactors | None = None,
) -> StressState:
    d = float(diameter)
    f = factors or StressFactors()
    A = np.pi * d**2 / 4
    Wb = np.pi * d**3 / 32
    Wt = np.pi * d**3 / 16
    sigma_N = float(section.normal) / A
    sigma_b = float(np.hypot(section.bending_y, section.bending_z)) / Wb
    tau = abs(float(section.torsion)) / Wt
    sigma_plus = f.Kt_axial * sigma_N + f.Kt_bending * sigma_b
    sigma_minus = f.Kt_axial * sigma_N - f.Kt_bending * sigma_b
    tau_factored = f.Kts_torsion * tau
    equivalent = max(
        np.sqrt(sigma_plus**2 + 3 * tau_factored**2),
        np.sqrt(sigma_minus**2 + 3 * tau_factored**2),
    )
    return StressState(
        float(x), d, sigma_N, sigma_b, tau, float(equivalent), sigma_plus, sigma_minus
    )

def stress_at_x(
    shaft,
    loads: Iterable[PointLoad],
    x: float,
    *,
    main_diameter: float | None = None,
    end_ratio: float = 0.6,
    factors: StressFactors | None = None,
) -> StressState:
    d = local_diameter(shaft, x, main_diameter=main_diameter, end_ratio=end_ratio)
    return stress_at_section(
        calculate_section(x, loads), x=x, diameter=d, factors=factors
    )

def stress_samples(
    shaft,
    loads: Iterable[PointLoad],
    *,
    main_diameter: float | None = None,
    end_ratio: float = 0.6,
    factors: StressFactors | None = None,
    samples_per_interval: int = 80,
) -> list[StressState]:
    loads = list(loads)
    xs = section_positions(
        shaft, samples_per_interval=samples_per_interval, jump_fraction=1e-9
    )
    return [
        stress_at_x(
            shaft,
            loads,
            float(x),
            main_diameter=main_diameter,
            end_ratio=end_ratio,
            factors=factors,
        )
        for x in xs
    ]

def worst_stress(
    shaft,
    cases: Mapping[str, Iterable[PointLoad]],
    *,
    yield_strength_pa: float,
    main_diameter: float | None = None,
    end_ratio: float = 0.6,
    shoulder_factors: StressFactors | None = None,
    samples_per_interval: int = 80,
) -> CriticalStress:
    Re = float(yield_strength_pa)
    L = float(shaft.track_width)
    bl = float(shaft.bearing_position)
    knots = [
        0.0,
        float(shaft.brake_position),
        bl,
        L / 2,
        L - bl,
        L - float(shaft.brake_position),
        L,
    ]
    critical = None
    for name, iterator in cases.items():
        loads = list(iterator)
        samples = stress_samples(
            shaft,
            loads,
            main_diameter=main_diameter,
            end_ratio=end_ratio,
            samples_per_interval=samples_per_interval,
        )
        if shoulder_factors is not None:

            left_step = bl
            right_step = L - bl
            eps_left = min(bl - knots[1], knots[3] - bl) * 1e-9
            eps_right = min(right_step - knots[3], knots[5] - right_step) * 1e-9
            for xx in (left_step - eps_left, right_step + eps_right):
                samples.append(
                    stress_at_x(
                        shaft,
                        loads,
                        xx,
                        main_diameter=main_diameter,
                        end_ratio=end_ratio,
                        factors=shoulder_factors,
                    )
                )
        selected = max(samples, key=lambda p: p.equivalent_von_mises)
        if (
            critical is None
            or selected.equivalent_von_mises > critical.state.equivalent_von_mises
        ):
            n = (
                Re / selected.equivalent_von_mises
                if selected.equivalent_von_mises
                else float("inf")
            )
            critical = CriticalStress(str(name), selected, float(n))
    return critical

def size_for_yield(
    shaft,
    cases: Mapping[str, Iterable[PointLoad]],
    *,
    yield_strength_pa: float,
    required_safety_factor: float = 2.5,
    end_ratio: float = 0.6,
    shoulder_factors: StressFactors | None = None,
    lower_diameter: float = 0.001,
    upper_diameter: float = 0.2,
    tolerance: float = 1e-7,
) -> tuple[float, CriticalStress]:
    cases = {name: list(loads) for name, loads in cases.items()}

    def measure(D):
        return worst_stress(
            shaft,
            cases,
            yield_strength_pa=yield_strength_pa,
            main_diameter=D,
            end_ratio=end_ratio,
            shoulder_factors=shoulder_factors,
            samples_per_interval=4,  # endpoints + intermediate checks
        )

    lo, hi = float(lower_diameter), float(upper_diameter)
    if measure(lo).safety_factor_yield >= required_safety_factor:
        return lo, measure(lo)
    if measure(hi).safety_factor_yield < required_safety_factor:
        raise ValueError("Upper diameter does not meet yield design constraint")
    while hi - lo > tolerance:
        mid = (lo + hi) / 2
        if measure(mid).safety_factor_yield >= required_safety_factor:
            hi = mid
        else:
            lo = mid
    return hi, measure(hi)

def plot_stress_profiles(
    shaft,
    loads: Iterable[PointLoad],
    *,
    case_name: str = "Bakaxel",
    main_diameter: float | None = None,
    end_ratio: float = 0.6,
    output_path=None,
    show: bool = False,
    samples_per_interval: int = 100,
):
    from pathlib import Path

    import matplotlib.pyplot as plt

    L = float(shaft.track_width)
    samples = stress_samples(
        shaft,
        list(loads),
        main_diameter=main_diameter,
        end_ratio=end_ratio,
        samples_per_interval=samples_per_interval,
    )
    x = np.array([s.x for s in samples])
    columns = [
        ("Axial normalstress", np.array([s.axial_normal for s in samples]) / 1e6),
        ("Bojnormalstress (max)", np.array([s.bending_normal for s in samples]) / 1e6),
        ("Vridskjuvspanning", np.array([s.torsional_shear for s in samples]) / 1e6),
        (
            "Von Mises (nominell)",
            np.array([s.equivalent_von_mises for s in samples]) / 1e6,
        ),
    ]
    fig, axes = plt.subplots(
        2, 2, figsize=(12, 8.4), sharex=True, constrained_layout=True
    )
    fig.suptitle(f"Nominella spanningar langs bakaxeln - {case_name}")
    colors = ["tab:blue", "tab:orange", "tab:green", "tab:red"]
    for ax, (title, values), color in zip(axes.flat, columns, colors):
        for i in range(6):
            a, b = i * samples_per_interval, (i + 1) * samples_per_interval
            ax.plot(x[a:b], values[a:b], linewidth=2, color=color)
        ax.set_title(title)
        ax.set_ylabel("MPa")
        ax.grid(alpha=0.2)
        ax.axhline(0, linewidth=0.8)
        for p in [
            shaft.brake_position,
            shaft.bearing_position,
            L / 2,
            L - shaft.bearing_position,
            L - shaft.brake_position,
        ]:
            ax.axvline(p, linestyle="--", linewidth=0.8, alpha=0.3)
        ax.set_xlim(0, L)
    for ax in axes[-1]:
        ax.set_xlabel("Position x [m]")
    if output_path is not None:
        path = Path(output_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=180, bbox_inches="tight")
    if show:
        plt.show()
    return fig, axes


def worst_fatigue(shaft, cases, material, main_diameter=None,
                  Kt_bending=1.0, q=1.0):
    # Kf används endast vid dimensionsövergångarna.
    if not 0 <= q <= 1:
        raise ValueError("q måste ligga mellan 0 och 1")

    Kf = 1 + q * (Kt_bending - 1)
    L = shaft.track_width
    bl = shaft.bearing_position
    eps = min(bl, L / 2 - bl) * 1e-9
    shoulders = (bl - eps, L - bl + eps)

    worst_case = ""
    worst_x = 0.0
    worst_sigma = 0.0
    worst_effective = 0.0

    for name, iterator in cases.items():
        loads = list(iterator)
        samples = stress_samples(
            shaft, loads, main_diameter=main_diameter,
            samples_per_interval=20,
        )
        samples += [
            stress_at_x(shaft, loads, x, main_diameter=main_diameter)
            for x in shoulders
        ]

        for state in samples:
            is_shoulder = any(abs(state.x - x) < eps * 0.1 for x in shoulders)
            effective = state.bending_normal * (Kf if is_shoulder else 1.0)

            if effective > worst_effective:
                worst_effective = effective
                worst_sigma = state.bending_normal
                worst_case = name
                worst_x = state.x

    n = (material.fatigue_strength / worst_effective
         if worst_effective else float("inf"))
    return worst_case, worst_x, worst_sigma, n


def size_for_fatigue(shaft, cases, material, safety,
                     Kt_bending=1.0, q=1.0):
    lo, hi = 0.001, 0.2
    cases = {name: list(loads) for name, loads in cases.items()}

    for _ in range(40):
        D = (lo + hi) / 2
        _, _, _, n = worst_fatigue(
            shaft, cases, material, main_diameter=D,
            Kt_bending=Kt_bending, q=q,
        )
        if n >= safety.fatigue_factor:
            hi = D
        else:
            lo = D

    _, _, _, n = worst_fatigue(
        shaft, cases, material, main_diameter=hi,
        Kt_bending=Kt_bending, q=q,
    )
    if n < safety.fatigue_factor:
        raise ValueError("Ingen godkänd diameter inom sökintervallet")
    return hi
