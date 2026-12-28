"""Absolute offset parameters for the unchanged installed demo GELLO node."""
import math
import numpy as np

PARAMETER_SEMANTICS = "demo_gello_fixed_offsets"


def validate_startup_alignment(cfg):
    if type(cfg['enabled']) is not bool:
        raise ValueError('startup_turn_alignment.enabled must be a YAML boolean')
    distance = cfg['max_reference_distance_deg']
    if not math.isfinite(distance) or not 0 < distance < 180:
        raise ValueError('Startup reference distance must be between 0 and 180 degrees')


def align_startup_offsets(raw_rad, result, max_distance_deg, j2_home_hold=False):
    """Choose one encoder turn at startup; never wrap subsequent commands.

    J2 may change turns only with the guarded HOME hold hook.
    Its raw goal and offset must shift together to preserve the reported angle.
    """
    raw = np.asarray(raw_rad, float)[:7]
    offsets = np.asarray(result['joint_offsets_deg'], float)
    signs = np.asarray(result['joint_signs'], float)
    home = np.asarray(result['reference_joints_rad'], float)
    if (any(x.shape != (7,) for x in (raw, offsets, signs, home))
            or not np.isfinite(np.r_[raw, offsets, signs, home]).all()
            or not np.isin(signs, [-1, 1]).all()):
        raise ValueError('Invalid saved calibration or startup encoder values')
    if not math.isfinite(max_distance_deg) or not 0 < max_distance_deg < 180:
        raise ValueError('Invalid startup reference window')
    reference_raw_deg = offsets + np.degrees(home) / signs
    delta = np.degrees(raw) - reference_raw_deg
    turns = np.zeros(7, dtype=int)
    turns[2:] = np.rint(delta[2:] / 360.).astype(int)
    if j2_home_hold:
        turns[1] = round(delta[1] / 360.)
    residual = delta - turns * 360.
    ambiguous = [i+1 for i in range(2, 7) if abs(residual[i]) > max_distance_deg]
    if ambiguous:
        raise ValueError('GELLO startup turn is ambiguous for joints %s. '
                         'Place GELLO near the calibrated HOME pose and retry verify; '
                         'saved calibration has not changed.' % ambiguous)
    effective = offsets + turns * 360.
    report = {'saved_joint_offsets_deg': offsets.tolist(),
              'startup_raw_deg': np.degrees(raw).tolist(),
              'reference_raw_deg': reference_raw_deg.tolist(),
              'encoder_turn_shifts': turns.tolist(),
              'runtime_joint_offsets_deg': effective.tolist(),
              'startup_reference_residual_deg': residual.tolist(),
              'active_joint_offsets_unchanged': [1] if turns[1] else [1, 2],
              'note': 'One-time whole-turn selection; runtime offsets stay fixed.'}
    runtime = dict(result, joint_offsets_deg=effective.tolist())
    return runtime, report


def validate(settings):
    if settings["expected_joint_ids"] != list(range(7)):
        raise ValueError("Expected seven arm IDs 0..6")
    signs = settings["expected_joint_signs"]
    target = settings["reference_joints_rad"]
    if len(signs) != 7 or any(sign not in (-1, 1) for sign in signs):
        raise ValueError("Expected seven joint signs")
    if len(target) != 7 or not np.isfinite(target).all():
        raise ValueError("Expected seven finite HOME angles")
    for key in ("snap_deg", "settle_s", "read_timeout_s"):
        if not math.isfinite(settings[key]) or settings[key] <= 0:
            raise ValueError("Invalid calibration." + key)
    if type(settings["apply_results"]) is not bool:
        raise ValueError("apply_results must be a YAML boolean")


def home_offsets(raw_rad, baseline_deg, signs, target_rad):
    """Add the legacy script's documented HOME correction to its snap baseline.

    The installed demo node uses q = (raw - offset) * sign. No startup snap,
    modulo, nearest-turn conversion or per-frame wrap is applied here.
    """
    raw = np.asarray(raw_rad, float)
    baseline = np.asarray(baseline_deg, float)
    signs = np.asarray(signs, float)
    target = np.asarray(target_rad, float)
    if (any(value.shape != (7,) for value in (raw, baseline, signs, target))
            or not np.isfinite(np.r_[raw, baseline, signs, target]).all()):
        raise ValueError("Invalid legacy calibration sample")
    if not np.isin(signs, [-1, 1]).all():
        raise ValueError("Invalid joint signs")
    baseline_q = (raw - np.radians(baseline)) * signs
    correction = np.degrees(baseline_q - target) / signs
    offsets = baseline + correction
    return {
        "raw_mean_deg": np.degrees(raw).tolist(),
        "legacy_snap_offsets_deg": baseline.tolist(),
        "home_corrections_deg": correction.tolist(),
        "selected_offsets_deg": offsets.tolist(),
        "joint_offsets_deg": offsets.tolist(),
        "reference_joints_rad": target.tolist(),
        "joint_signs": signs.astype(int).tolist(),
        "parameter_semantics": PARAMETER_SEMANTICS,
        "encoder_convention": "installed_demo_signed_continuous_fixed_offset",
    }


def migrate_saved_result(result):
    """Reuse measured absolute offsets; never interpret user trim as an offset."""
    if result.get("applied") is not True:
        raise ValueError("Only a successful saved calibration can be reused")
    if result.get("parameter_semantics") == PARAMETER_SEMANTICS:
        offsets = result.get("joint_offsets_deg")
    else:
        offsets = result.get("selected_offsets_deg")
    if offsets is None or np.asarray(offsets).shape != (7,) or not np.isfinite(offsets).all():
        raise ValueError("Saved absolute offsets are missing; user trim cannot be used as demo offsets")
    converted = dict(result)
    previous = converted.get("parameter_semantics")
    converted.pop("user_offsets_deg", None)
    converted.pop("startup_snap_deg", None)
    converted.update({
        "joint_offsets_deg": [float(value) for value in offsets],
        "parameter_semantics": PARAMETER_SEMANTICS,
        "encoder_convention": "installed_demo_signed_continuous_fixed_offset",
    })
    if previous != PARAMETER_SEMANTICS:
        converted["previous_parameter_semantics"] = previous
        converted["validation_status"] = "requires_review_after_incident"
    return converted
