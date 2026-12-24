"""Inclusive error limits shared by dual navigation and offline rehearsals."""
import math


def within_limit(magnitude: float, limit: float) -> bool:
    """Compare a nonnegative error in metres or radians with a positive limit.

    Subtracting WORLD coordinates (e.g. 2.2 - 2.0) or wrapping a heading
    can put an exact boundary just above its float representation. Use the
    workbench's absolute roundoff allowance without scaling by the limit.
    """
    if not (0 <= magnitude < math.inf and 0 < limit < math.inf):
        return False
    return magnitude <= limit or math.isclose(magnitude, limit, rel_tol=0, abs_tol=1e-12)


def within_arrival_tolerance(horizontal_m: float, vertical_m: float, heading_rad: float, *,
                             xy_tolerance_m: float, z_tolerance_m: float,
                             yaw_tolerance_rad: float) -> bool:
    """Check horizontal distance, height error and shortest yaw error separately."""
    return (within_limit(horizontal_m, xy_tolerance_m)
            and within_limit(abs(vertical_m), z_tolerance_m)
            and within_limit(abs(heading_rad), yaw_tolerance_rad))
