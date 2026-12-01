import numpy as np
import pytest

from axle_equilibrium import AxleEquilibrium, symbolic_bearing_forces
from internal_forces import equilibrium_residuals, assert_equilibrium


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_five_bearing_equations(shaft, cases, name):
    result = cases[name]
    brakes = [load for load in result.loads if "brake disc" in load.label.lower()]
    model = AxleEquilibrium(shaft)

    residuals = model.equilibrium_residuals(
        result.wheel_forces,
        result.bearing_forces,
        brake_force_left=brakes[0].force[1],
        brake_force_right=brakes[1].force[1],
    )
    assert np.allclose(list(residuals.values()), 0, atol=1e-8)


@pytest.mark.parametrize("name", ["acceleration", "braking", "cornering"])
def test_six_global_equations(cases, name):
    loads = cases[name].loads
    residuals = equilibrium_residuals(loads)
    assert set(residuals) == {"Fx", "Fy", "Fz", "Mx", "My", "Mz"}
    assert np.allclose(list(residuals.values()), 0, atol=1e-8)
    assert_equilibrium(loads)


def test_wrong_motor_sign_is_detected(cases):
    from dataclasses import replace
    loads = cases["acceleration"].loads.copy()
    index = next(i for i, load in enumerate(loads) if load.label == "Motor")
    motor = loads[index]
    loads[index] = replace(motor, moment=(-motor.moment[0], 0, 0))
    with pytest.raises(AssertionError):
        assert_equilibrium(loads)


def test_symbolic_reactions_have_five_unknowns():
    result = symbolic_bearing_forces()
    assert len(result) == 5
    assert all(expression is not None for expression in result.values())


def test_bearing_symmetry_acceleration(cases):
    b = cases["acceleration"].bearing_forces
    assert b.left_vertical == pytest.approx(b.right_vertical)
    assert b.left_longitudinal == pytest.approx(b.right_longitudinal)
    assert b.left_axial == pytest.approx(0)
