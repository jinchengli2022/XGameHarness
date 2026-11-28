"""Slice decoded public_v2 trajectories, retaining the current-state anchor."""
import logging

import numpy as np

logger = logging.getLogger(__name__)


class TrajectoryError(ValueError):
    """Local validation detail safe to display (no server text or credentials)."""


def execution_prefix(outputs, *, prediction_steps=32, execute_steps=8):
    if not isinstance(outputs, dict) or outputs.get("error"):
        raise ValueError("cannot execute an invalid/error response")
    # Public-v2 decode_form2 produces flat arrays. Never silently accept an
    # envelope that the vendor executor could unwrap and use instead of these.
    if any(key in outputs for key in ("action", "pred", "actions")):
        raise ValueError("manual executor requires decoded flat public_v2 output")
    if type(execute_steps) is not int or not 1 <= execute_steps <= prediction_steps:
        raise ValueError("invalid execution horizon")
    widths = {"follow1_pos": 7, "follow2_pos": 7, "action_pred": 14}
    if any(key.startswith(("follow_left", "follow_right", "follow1_", "follow2_"))
           and key not in widths for key in outputs):
        raise ValueError("alternate arm command fields could override the execution prefix")
    body_keys = {"head_pos", "lift", "velocity_decomposed_odom", "velocity_decomposed",
                 "car_pose", "car_pose_odom"}
    if body_keys.intersection(outputs):
        raise ValueError("body trajectories are not supported by the initial arm-only mode")
    arrays = {}
    for key, width in widths.items():
        if key not in outputs:
            raise ValueError(f"missing decoded trajectory: {key}")
        value = np.asarray(outputs[key], dtype=np.float64)
        if value.shape != (prediction_steps + 1, width) or not np.isfinite(value).all():
            raise ValueError(f"invalid full decoded trajectory: {key} {value.shape}")
        arrays[key] = value
    paired = np.concatenate((arrays["follow1_pos"], arrays["follow2_pos"]), axis=1)
    if not np.array_equal(paired, arrays["action_pred"]):
        raise ValueError("action_pred disagrees with paired arm trajectories")
    for key in ("follow1_pos", "follow2_pos"):
        grip = arrays[key][:, 6]
        # Zero is nominal closure, not the controller's lower bound. The
        # reviewed EX001 controller accepts -0.1; measured closed positions
        # can be slightly negative. Preserve the anchor and predictions as-is.
        # Keep the G-specific upper bound, never adopt the shared H/G 4.6 cap.
        logger.info("BRIGHT2 %s gripper anchor=%.6f predictions=[%.6f, %.6f]",
                    key, grip[0], grip[1:].min(), grip[1:].max())
        invalid = np.flatnonzero((grip < -0.1) | (grip > 1.526))
        if invalid.size:
            row = int(invalid[0])
            origin = "anchor" if row == 0 else f"prediction step {row}"
            raise TrajectoryError(
                f"G gripper outside [-0.1, 1.526]: {key}, {origin}={grip[row]:.6f}; "
                f"anchor={grip[0]:.6f}, predictions=[{grip[1:].min():.6f}, {grip[1:].max():.6f}]")
    result = dict(outputs)
    for key, value in arrays.items():
        result[key] = value[:execute_steps + 1].copy()
    return result
