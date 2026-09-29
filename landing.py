import numpy as np


def evaluate_landing(
    t,
    y,
    rf,
    vf,
    terrain_height,
    dry_mass,
    max_thrust,
    final_time,
    position_tolerance=1.0,
    velocity_tolerance=0.5,
    clearance_tolerance=1.0,
):
    """Classify an accepted state as landed, unsafe, timed out, or in flight."""
    y = np.asarray(y, dtype=float)
    position_error = float(np.linalg.norm(y[0:3] - rf))
    velocity_error = float(np.linalg.norm(y[3:6] - vf))
    clearance = None if terrain_height is None else float(y[2] - terrain_height)
    terminal_thrust = float(np.linalg.norm(y[7:10])*y[6])

    result = {
        "position_error": position_error,
        "velocity_error": velocity_error,
        "terrain_clearance": clearance,
        "remaining_mass": float(y[6]),
        "terminal_thrust": terminal_thrust,
        "stop": False,
        "success": False,
    }

    if not np.all(np.isfinite(y)):
        return {**result, "stop": True, "reason": "non_finite_state"}
    if clearance is not None and clearance < -0.1:
        return {**result, "stop": True, "reason": "terrain_impact"}
    if y[6] <= dry_mass:
        return {**result, "stop": True, "reason": "dry_mass_reached"}

    landed = (
        position_error <= position_tolerance
        and velocity_error <= velocity_tolerance
        and clearance is not None
        and -0.1 <= clearance <= clearance_tolerance
        and terminal_thrust <= max_thrust*(1.0 + 1e-9)
    )
    if landed:
        return {**result, "stop": True, "success": True, "reason": "landed"}
    if t >= final_time:
        return {**result, "stop": True, "reason": "time_limit"}
    return result
