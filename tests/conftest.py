import pytest
from models import Vehicle, ShaftGeometry


@pytest.fixture
def vehicle():
    return Vehicle(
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


@pytest.fixture
def shaft():
    return ShaftGeometry(
        track_width=1.1,
        bearing_position=0.15,
        wheel_diameter=0.32,
        brake_position=0.10,
        brake_radius=0.08,
        sprocket_position=0.25,
        sprocket_radius=0.10,
        shaft_diameter=0.03,
        fillet_radius=0.002,
    )


@pytest.fixture
def cases(vehicle, shaft):
    from analysis import build_cases
    return build_cases(vehicle, shaft)
