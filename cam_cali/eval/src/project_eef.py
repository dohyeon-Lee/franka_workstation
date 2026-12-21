"""Calibration workflow's automatic review stays view-only."""
from .settings import load_settings, EVAL_ROOT
from .viewer import run_viewer


def evaluate(session, result, source=None):
    settings, _ = load_settings(EVAL_ROOT/'config.yaml')
    settings['motion']['enabled'] = False
    result = dict(result, _result_file=str(session/'result.json'))
    if source is not None:
        run_viewer(source, result, settings, allow_motion=False)
    else:
        from src.runtime import CalibrationRuntime
        with CalibrationRuntime(result['config'], move_home=False) as runtime:
            run_viewer(runtime, result, settings, allow_motion=False)
