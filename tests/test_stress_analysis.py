from types import SimpleNamespace
import math
import matplotlib.pyplot as plt
import pytest

from internal_forces import SectionForces
from stress_analysis import (
    StressFactors, local_diameter, stress_at_section,
    worst_stress, size_for_yield, plot_stress_profiles,
)
from plot_sections import plot_axle_sections


def test_diameter_steps(shaft):
    L = shaft.track_width
    bl = shaft.bearing_position
    D = shaft.shaft_diameter
    assert local_diameter(shaft, bl-1e-6) == pytest.approx(0.6*D)
    assert local_diameter(shaft, bl+1e-6) == pytest.approx(D)
    assert local_diameter(shaft, L-bl-1e-6) == pytest.approx(D)
    assert local_diameter(shaft, L-bl+1e-6) == pytest.approx(0.6*D)
    assert local_diameter(shaft, 0.5*L) == pytest.approx(D)


def test_stress_formulas():
    forces = SectionForces(200, 0, 0, 500, 300, 400)
    d = 0.03
    stress = stress_at_section(forces, x=0.2, diameter=d)

    area = math.pi*d**2/4
    bending = math.pi*d**3/32
    torsion = math.pi*d**3/16
    sigma_N = 200/area
    sigma_b = 500/bending
    tau = 500/torsion
    sigma_vm = math.sqrt((sigma_N + sigma_b)**2 + 3*tau**2)

    assert stress.axial_normal == pytest.approx(sigma_N)
    assert stress.bending_normal == pytest.approx(sigma_b)
    assert stress.torsional_shear == pytest.approx(tau)
    assert stress.equivalent_von_mises == pytest.approx(sigma_vm)


def test_stress_concentration_factors():
    forces = SectionForces(0, 0, 0, 500, 300, 400)
    original = stress_at_section(forces, x=0.2, diameter=0.03)
    factors = StressFactors(Kt_bending=2, Kts_torsion=1.5)
    amplified = stress_at_section(forces, x=0.2, diameter=0.03, factors=factors)
    assert amplified.equivalent_von_mises > original.equivalent_von_mises


@pytest.mark.parametrize("factor", [0, -2, 0.8])
def test_invalid_Kt(factor):
    with pytest.raises(ValueError):
        StressFactors(Kt_bending=factor)


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_critical_stress_is_finite(shaft, cases, name):
    result = worst_stress(
        shaft, {name: cases[name].loads}, yield_strength_pa=350e6
    )
    assert result.state.equivalent_von_mises > 0
    assert math.isfinite(result.safety_factor_yield)
    assert 0 < result.state.x < shaft.track_width


def test_yield_sizing(shaft, cases):
    loads = {name: result.loads for name, result in cases.items()}
    D, critical = size_for_yield(
        shaft, loads, yield_strength_pa=350e6,
        required_safety_factor=2.5,
    )
    assert 0.001 < D < 0.2
    assert critical.safety_factor_yield >= 2.5 - 1e-6

    too_small = worst_stress(
        shaft, loads, yield_strength_pa=350e6, main_diameter=D*0.9
    )
    assert too_small.safety_factor_yield < 2.5


def test_yield_sizing_with_Kt(shaft, cases):
    loads = {name: result.loads for name, result in cases.items()}
    D_nominal, _ = size_for_yield(shaft, loads, yield_strength_pa=350e6)
    D_notched, _ = size_for_yield(
        shaft, loads, yield_strength_pa=350e6,
        shoulder_factors=StressFactors(Kt_axial=1.5, Kt_bending=2.0, Kts_torsion=1.5),
    )
    assert D_notched >= D_nominal


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_plots_can_be_saved(shaft, cases, name, tmp_path):
    loads = cases[name].loads
    filename = tmp_path / f"section_{name}.png"
    fig, _ = plot_axle_sections(shaft, loads, output_path=filename)
    plt.close(fig)
    assert filename.exists()
    assert filename.stat().st_size > 1000

    filename = tmp_path / f"stress_{name}.png"
    fig, _ = plot_stress_profiles(shaft, loads, output_path=filename)
    plt.close(fig)
    assert filename.exists()
    assert filename.stat().st_size > 1000
