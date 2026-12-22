"""Process-local fix for numeric camera_image_size mistaken for RGB statistics."""


def install():
    import numpy as np
    from lerobot.datasets import compute_stats

    if getattr(compute_stats._validate_stat_value, '_franka_lab_camera_size_fix', False):
        return
    original = compute_stats._validate_stat_value

    def validate(value, key, feature_key):
        if feature_key.startswith('observation.camera_image_size.'):
            # Keep the library's ndarray, ndim and count validation. Only its
            # substring-based RGB classification is inappropriate for this field.
            original(value, key, 'numeric_camera_resolution')
            expected = (1,) if key == 'count' else (2,)
            if value.shape != expected:
                raise ValueError(f'{feature_key}/{key} must have shape {expected}, got {value.shape}')
            return
        return original(value, key, feature_key)

    validate._franka_lab_camera_size_fix = True
    compute_stats._validate_stat_value = validate
