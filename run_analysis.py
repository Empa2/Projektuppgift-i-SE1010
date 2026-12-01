from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from analysis import build_cases
from internal_forces import calculate_section
from models import Material, SafetyFactors, ShaftGeometry, StressFactors, Vehicle
from plot_sections import plot_axle_sections
from stress_analysis import (
    plot_stress_profiles,
    size_for_fatigue,
    size_for_yield,
    stress_samples,
    worst_fatigue,
    worst_stress,
)

vehicle = Vehicle(
    mass=150.0,
    max_speed=100 / 3.6,
    acceleration=6.0,
    deceleration=15.0,
    drag_coefficient=0.3,
    frontal_area=0.5,
    d_front=0.8,
    d_back=0.3,
    cg_height=0.45,
    drag_height_offset=0.2,
    corner_radius=10.0,
)

shaft = ShaftGeometry(
    track_width=1.10,
    bearing_position=0.15,
    wheel_diameter=0.32,
    brake_position=0.10,
    brake_radius=0.08,
    sprocket_position=0.25,
    sprocket_radius=0.10,
    shaft_diameter=0.03,
    fillet_radius=0.002,
)

# Byt till None om ni ännu inte valt material.
material = Material(
    yield_strength=355e6,
    fatigue_strength=180e6,
)

safety = SafetyFactors()

# Testvärden – byt till faktorer från formelsamlingen.
stress_factors = StressFactors(
    Kt_axial=1.5,
    Kt_bending=1.8,
    Kts_torsion=1.4,
)


def print_results(name, result):
    print(f"\n{name.upper()}  |  v = {result.speed:.2f} m/s")
    w = result.wheel_forces
    b = result.bearing_forces

    print(f"  Bakhjul V: {w.rear_left_vertical:.1f}, {w.rear_right_vertical:.1f} N")
    print(
        f"  Bakhjul F: {w.rear_left_longitudinal:.1f}, {w.rear_right_longitudinal:.1f} N"
    )
    print(f"  Bakhjul H: {w.rear_left_lateral:.1f}, {w.rear_right_lateral:.1f} N")
    print(
        f"  Lager: RAx={b.left_axial:.1f}, RAy={b.left_longitudinal:.1f}, "
        f"RBy={b.right_longitudinal:.1f}, RAz={b.left_vertical:.1f}, "
        f"RBz={b.right_vertical:.1f} N"
    )

    points = [
        0,
        shaft.brake_position,
        shaft.bearing_position,
        shaft.track_width / 2,
        shaft.track_width - shaft.bearing_position,
        shaft.track_width - shaft.brake_position,
        shaft.track_width,
    ]

    print("  x [m]     N       Ty       Tz       Mx       My       Mz")
    for a, b in zip(points[:-1], points[1:]):
        x = (a + b) / 2
        s = calculate_section(x, result.loads)
        print(
            f"  {x:5.3f} {s.normal:8.1f} {s.shear_y:8.1f} "
            f"{s.shear_z:8.1f} {s.torsion:8.1f} "
            f"{s.bending_y:8.1f} {s.bending_z:8.1f}"
        )


def plot_final_stress(shaft, loads, diameter, material, safety, output):
    names = {
        "acceleration": "Acceleration",
        "braking": "Bromsning",
        "cornering": "Kurvtagning",
    }
    colors = {
        "acceleration": "tab:blue",
        "braking": "tab:red",
        "cornering": "tab:green",
    }

    fig, axes = plt.subplots(
        3,
        1,
        figsize=(11, 10),
        sharex=True,
        sharey=True,
        constrained_layout=True,
    )
    samples_per_interval = 100
    allowed = material.yield_strength / safety.yield_factor / 1e6

    for ax, (name, case_loads) in zip(axes, loads.items()):
        samples = stress_samples(
            shaft,
            case_loads,
            main_diameter=diameter,
            samples_per_interval=samples_per_interval,
        )
        x = np.array([s.x for s in samples])
        vm = np.array([s.equivalent_von_mises / 1e6 for s in samples])

        for i in range(len(samples) // samples_per_interval):
            a = i * samples_per_interval
            b = (i + 1) * samples_per_interval
            ax.plot(
                x[a:b],
                vm[a:b],
                color=colors.get(name, "tab:blue"),
                linewidth=2,
                label="Nominell von Mises" if i == 0 else None,
            )

        ax.axhline(
            allowed, color="black", linestyle="--", label="Tillåten effektivspänning"
        )
        for position in (
            shaft.bearing_position,
            shaft.track_width - shaft.bearing_position,
        ):
            ax.axvline(position, color="gray", linestyle=":", alpha=0.6)

        ax.set_title(names.get(name, name))
        ax.set_ylabel("Effektivspänning [MPa]")
        ax.set_xlim(0, shaft.track_width)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.25)
        ax.legend(loc="upper center")

    axes[-1].set_xlabel("Position längs axeln x [m]")
    fig.suptitle(
        f"Nominell effektivspänning vid D = {diameter * 1000:.2f} mm",
        fontsize=15,
    )

    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=300, bbox_inches="tight")
    plt.close(fig)


def main():
    output = Path("plots")
    cases = build_cases(vehicle, shaft)
    loads = {name: result.loads for name, result in cases.items()}

    diameter = shaft.shaft_diameter

    if material is not None:
        factors = stress_factors if stress_factors != StressFactors() else None

        diameter_yield, _ = size_for_yield(
            shaft,
            loads,
            yield_strength_pa=material.yield_strength,
            required_safety_factor=safety.yield_factor,
            shoulder_factors=factors,
        )
        diameter_fatigue = size_for_fatigue(shaft, loads, material, safety)
        diameter = max(diameter_yield, diameter_fatigue)

        critical = worst_stress(
            shaft,
            loads,
            yield_strength_pa=material.yield_strength,
            main_diameter=diameter,
            shoulder_factors=factors,
        )
        fatigue_case, fatigue_x, fatigue_stress, fatigue_n = worst_fatigue(
            shaft, loads, material, main_diameter=diameter
        )

        print("\nDIMENSIONERING")
        print(f"  Startdiameter: {shaft.shaft_diameter * 1000:.2f} mm")
        print(f"  Diameter mot plasticering: {diameter_yield * 1000:.2f} mm")
        print(f"  Diameter mot utmattning: {diameter_fatigue * 1000:.2f} mm")
        print(f"  Slutlig D: {diameter * 1000:.2f} mm")
        print(f"  Slutlig d: {0.6 * diameter * 1000:.2f} mm")
        print(f"  Kritiskt fall mot plasticering: {critical.case}")
        print(
            f"  Max lokal von Mises vid slutlig D: {critical.state.equivalent_mpa:.2f} MPa"
        )
        print(f"  Säkerhet mot plasticering: {critical.safety_factor_yield:.2f}")
        print(
            f"  Kritiskt fall mot utmattning: {fatigue_case} vid x = {fatigue_x:.3f} m"
        )
        print(
            f"  Max nominell böjspänning vid slutlig D: {fatigue_stress / 1e6:.2f} MPa"
        )
        print(f"  Säkerhet mot utmattning: {fatigue_n:.2f}")
        print("  Kontrollera Kt-värden mot den slutliga geometrin.")

        plot_final_stress(
            shaft,
            loads,
            diameter,
            material,
            safety,
            output / "stress" / "stress_final_diameter.png",
        )
    else:
        print("\nInget material angivet: spänningar beräknas vid startdiametern.")

    for name, result in cases.items():
        print_results(name, result)

        fig, _ = plot_axle_sections(
            shaft,
            result.loads,
            case_name=name,
            output_path=output / "snitt" / f"snitt_{name}.png",
        )
        plt.close(fig)

        fig, _ = plot_stress_profiles(
            shaft,
            result.loads,
            case_name=name,
            main_diameter=diameter,
            output_path=output / "stress" / f"stress_{name}.png",
        )
        plt.close(fig)

    print(f"\nDiagram sparade i {output.resolve()}")


if __name__ == "__main__":
    main()
