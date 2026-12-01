import numpy as np
from models import BearingForces, ShaftGeometry, WheelForces

class AxleEquilibrium:

    def __init__(self, shaft: ShaftGeometry):
        self.shaft = shaft

    def bearing_forces(
        self,
        wheel_forces: WheelForces,
        brake_force_left: float = 0.0,
        brake_force_right: float = 0.0,
    ) -> BearingForces:
        L = self.shaft.track_width
        bl = self.shaft.bearing_position
        bb = self.shaft.brake_position
        rh = self.shaft.wheel_diameter / 2

        Vbv = wheel_forces.rear_left_vertical
        Vbh = wheel_forces.rear_right_vertical
        Hbv = wheel_forces.rear_left_lateral
        Hbh = wheel_forces.rear_right_lateral
        FDv = wheel_forces.rear_left_longitudinal
        FDh = wheel_forces.rear_right_longitudinal
        Fbv = brake_force_left
        Fbh = brake_force_right

        # Matrix columns correspond to [R_Ax, R_Ay, R_By, R_Az, R_Bz].
        matrix = np.array(
            [
                [1, 0, 0, 0, 0],  # Fx
                [0, 1, 1, 0, 0],  # Fy
                [0, 0, 0, 1, 1],  # Fz
                [0, 0, 0, -bl, -(L - bl)],  # My
                [0, bl, (L - bl), 0, 0],  # Mz
            ],
            dtype=float,
        )

        rhs = np.array(
            [
                -(Hbv + Hbh),
                -(FDv + FDh + Fbv + Fbh),
                -(Vbv + Vbh),
                L * Vbh + rh * (Hbv + Hbh),
                -(L * FDh + bb * Fbv + (L - bb) * Fbh),
            ],
            dtype=float,
        )

        RAx, RAy, RBy, RAz, RBz = np.linalg.solve(matrix, rhs)
        return BearingForces(
            left_axial=float(RAx),
            left_longitudinal=float(RAy),
            right_longitudinal=float(RBy),
            left_vertical=float(RAz),
            right_vertical=float(RBz),
        )

    def equilibrium_residuals(
        self,
        wheel_forces: WheelForces,
        reactions: BearingForces,
        brake_force_left: float = 0.0,
        brake_force_right: float = 0.0,
    ) -> dict[str, float]:
        L = self.shaft.track_width
        bl = self.shaft.bearing_position
        bb = self.shaft.brake_position
        rh = self.shaft.wheel_diameter / 2

        Vbv = wheel_forces.rear_left_vertical
        Vbh = wheel_forces.rear_right_vertical
        Hbv = wheel_forces.rear_left_lateral
        Hbh = wheel_forces.rear_right_lateral
        FDv = wheel_forces.rear_left_longitudinal
        FDh = wheel_forces.rear_right_longitudinal
        Fbv = brake_force_left
        Fbh = brake_force_right

        return {
            "Fx": reactions.left_axial + Hbv + Hbh,
            "Fy": reactions.left_longitudinal
            + reactions.right_longitudinal
            + FDv
            + FDh
            + Fbv
            + Fbh,
            "Fz": reactions.left_vertical + reactions.right_vertical + Vbv + Vbh,
            "My": -bl * reactions.left_vertical
            - (L - bl) * reactions.right_vertical
            - L * Vbh
            - rh * (Hbv + Hbh),
            "Mz": bl * reactions.left_longitudinal
            + (L - bl) * reactions.right_longitudinal
            + L * FDh
            + bb * Fbv
            + (L - bb) * Fbh,
        }
