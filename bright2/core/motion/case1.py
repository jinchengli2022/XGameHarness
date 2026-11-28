"""Case 1 geometry and ordered checkpoints; no hardware or experimental imports."""
import math
import numpy as np
from bright2.core.frames import rigid

# Each entry describes ONE operation followed by a human checkpoint.
STEPS = (
    ("open", "cup.grasp", "empty_gripper_open"),
    ("pregrasp", "cup.grasp", "approach_corridor_clear"),
    ("approach", "cup.grasp", "fingers_correctly_aligned"),
    ("close", "cup.grasp", "cup_secure"),
    ("lift", "cup.grasp", "cup_lifted_without_slip"),
    ("transfer", "cup.cover_die", "mouth_above_white_die"),
    ("cover", "cup.cover_die", "die_covered_not_pressed"),
    ("reveal", "cup.reveal", "vertical_reveal_die_undisturbed"),
    ("return", "cup.place", "above_original_parking"),
    ("lower", "cup.place", "cup_supported_at_original_parking"),
    ("release", "cup.place", "cup_released_stable"),
    ("retreat", "cup.place", "gripper_clear_cup_at_original_parking"),
)
HELD_STEPS = {"lift", "transfer", "cover", "reveal", "return", "lower"}


def unit(value):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all() or abs(np.linalg.norm(vector)-1) > .001:
        raise ValueError("Expected a measured unit vector")
    return vector


def vertical_in_neutral(base_neutral):
    """base_link +Z expressed in left_neutral; neutral Z is not assumed vertical."""
    return rigid(base_neutral)[:3, :3].T @ np.array([0., 0., 1.])


def build_geometry(cup_pose, die_pose, profile, up_neutral):
    """All positions remain left_neutral.

    Support height comes from the initial resting cup's modeled mouth. This is
    conditional on an explicit human confirmation of a common level support,
    not an independent environmental measurement.
    """
    cup = rigid(cup_pose); die = rigid(die_pose); up = unit(up_neutral)
    die_center = (die @ np.r_[profile['die_center_die_m'], 1])[:3]
    grasp = rigid(profile["T_cup_tcp"])
    mouth_local = np.asarray(profile["mouth_center_cup_m"], dtype=float)
    axis = cup[:3, :3] @ unit(profile["opening_axis_cup"])
    if axis @ -up < math.cos(math.radians(2)):
        raise ValueError("Case 1 requires cup opening down within 2 degrees of base_link -Z")
    mouth = (cup @ np.r_[mouth_local, 1])[:3]
    support_height = float(mouth @ up)
    if abs(float((die_center-mouth) @ up)-profile['die_size_m']/2) > .002+profile['position_uncertainty_m']:
        raise ValueError("Die center inconsistent with initial cup-mouth support height; inspect scene/model offsets")
    margin = profile["margin_m"]; uncertainty = profile["position_uncertainty_m"]
    inner = profile["cup_inner_radius_m"]; outer = profile["cup_outer_radius_m"]
    if inner >= outer: raise ValueError("Inner cup radius must be less than outer radius")
    if inner <= math.sqrt(3)*profile["die_size_m"]/2 + margin + 2*uncertainty:
        raise ValueError("Insufficient cup aperture clearance for die and uncertainty")
    if profile["cup_inner_height_m"] <= profile["die_size_m"]+margin+2*uncertainty:
        raise ValueError("Insufficient interior cup height")
    if profile["lift_m"] <= profile["die_size_m"]+margin+2*uncertainty:
        raise ValueError("Lift is too short to clear die")
    delta = die_center-mouth
    lateral = delta-up*float(delta @ up)
    if np.linalg.norm(lateral) < outer+profile["die_size_m"]+margin:
        raise ValueError("Initial cup and die must be separated")
    approach = np.asarray(profile["pregrasp_offset_neutral_m"], dtype=float)
    if abs(float(approach @ up)) > .001 or not .03 <= np.linalg.norm(approach) <= .12:
        raise ValueError("Pregrasp offset in left_neutral must be horizontal relative to base_link Z and 30..120 mm")
    tcp = cup @ grasp
    pre = tcp.copy(); pre[:3, 3] += approach
    lifted = tcp.copy(); lifted[:3, 3] += up*profile["lift_m"]
    cover = tcp.copy(); cover[:3, 3] += lateral
    above = cover.copy(); above[:3, 3] += up*profile["lift_m"]
    targets = {"pregrasp": pre, "approach": tcp, "lift": lifted, "transfer": above,
               "cover": cover, "reveal": above, "return": lifted, "lower": tcp, "retreat": pre}
    geometry = {"frame": "left_neutral", "profile": profile, "T_neutral_cup_initial": cup.tolist(),
                "T_neutral_die_initial": die.tolist(), "T_tcp_cup": np.linalg.inv(grasp).tolist(),
                "die_center_neutral_m": die_center.tolist(), "up_neutral": up.tolist(),
                "support_height_m": support_height,
                "support_source": "initial_cup_mouth_with_operator_level_support_confirmation",
                "targets_neutral": {k: v.tolist() for k, v in targets.items()}}
    for step, pose in targets.items(): check_pose(geometry, pose, step, tolerance=.001)
    return geometry


def check_pose(geometry, tcp_neutral, step, *, tolerance=.002):
    """Check geometry relative to the confirmed resting cup reference."""
    p = geometry["profile"]; tcp = rigid(tcp_neutral); up = np.asarray(geometry['up_neutral'])
    height = float(tcp[:3, 3] @ up)-geometry['support_height_m']
    if height-p["tool_radius_m"] < p["position_uncertainty_m"]-tolerance:
        raise ValueError("Declared gripper envelope crosses initial cup support reference/uncertainty margin")
    if height > .6: raise ValueError("TCP exceeds Case 1 height envelope above initial cup support")
    die_clearance = np.linalg.norm(tcp[:3, 3]-np.asarray(geometry['die_center_neutral_m']))
    if die_clearance < p['tool_radius_m']+math.sqrt(3)*p['die_size_m']/2+p['margin_m']+p['position_uncertainty_m']-tolerance:
        raise ValueError('Declared gripper envelope intersects die clearance')
    if step in HELD_STEPS:
        cup = tcp @ rigid(geometry["T_tcp_cup"])
        mouth = (cup @ np.r_[p["mouth_center_cup_m"], 1])[:3]
        axis = cup[:3, :3] @ unit(p["opening_axis_cup"])
        tilt = math.acos(float(np.clip(-axis @ up, -1, 1)))
        if tilt > math.radians(3): raise ValueError("Held cup is no longer opening down")
        floor = -tolerance if step in ("lift", "cover", "reveal", "lower") else p["die_size_m"]+p["margin_m"]
        height = float(mouth @ up)-geometry['support_height_m']
        if height-p["cup_outer_radius_m"]*math.sin(tilt) < floor:
            raise ValueError("Held cup crosses initial support reference or transit clearance")
