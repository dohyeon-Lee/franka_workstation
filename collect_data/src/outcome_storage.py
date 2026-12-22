"""Route the unchanged frame serializer into independent outcome datasets."""
import json
import math


# The NUC reports 1 - width / 80 mm. The Robotiq can open to 85 mm.
MIN_GRIPPER = 1 - 85 / 80
GRIPPER_FIELDS = {'joint_positions': 8, 'joint_velocities': 8,
                  'cartesian_position': 7, 'gripper_position': 1}


def recording_step(step):
    """Saturate physical overtravel only in the saved DROID observation."""
    states = step['states']
    if 'gripper_position' not in states:
        return step
    saved = states.copy()
    for field, size in GRIPPER_FIELDS.items():
        if field not in states:
            continue
        values = states[field]
        if len(values) != size:
            raise ValueError(f'Expected {size} entries for {field}')
        grip = values[-1]
        # Allow float32 rounding at both endpoints. Do not mask bad telemetry.
        if not math.isfinite(grip) or not MIN_GRIPPER - 1e-6 <= grip <= 1 + 1e-6:
            raise ValueError(f'Invalid gripper reading in {field}: {grip}')
        if grip < 0 or grip > 1:
            saved[field] = [*values[:-1], min(1.0, max(0.0, grip))]
    return dict(step, states=saved)


def split_collector_class(base_class):
    class WriterView:
        def __init__(self,owner,outcome):
            self.owner=owner
            self.lerobot_root=owner.dataset_dir/outcome/'lerobot'
            self.lerobot_dataset=None

        def __getattr__(self,key):return getattr(self.owner,key)

        def _create_lerobot_dataset(self,steps):
            return base_class._create_lerobot_dataset(self,steps)

        def save(self,steps,success):
            frames = [recording_step(step) for step in steps]
            result = base_class._save_lerobot_episode(self, frames, success)
            # Finish Parquet footers and metadata before the queue acknowledges
            # success and removes its raw recovery file. Reopen on the next
            # episode so the library advances file indices safely.
            self.lerobot_dataset.finalize()
            self.lerobot_dataset=None
            return result

    class FinalizeAll:
        def __init__(self,views):self.views=views
        def finalize(self):
            for view in self.views.values():
                if view.lerobot_dataset is not None:view.lerobot_dataset.finalize()

    class SplitCollector(base_class):
        def _next_episode_id(self):
            if (self.dataset_dir/'lerobot/meta/info.json').exists():
                raise RuntimeError('Split the mixed dataset into success and failure datasets first.')
            total=0
            for outcome in ('success','failure'):
                path=self.dataset_dir/outcome/'lerobot/meta/info.json'
                if path.is_file():total+=int(json.loads(path.read_text())['total_episodes'])
            return total

        def __init__(self):
            super().__init__()
            self._outcome_views={key:WriterView(self,key) for key in ('success','failure')}
            # The original shutdown path finalizes this object after joining
            # its single background writer. Each view owns its own handle.
            self.lerobot_dataset=FinalizeAll(self._outcome_views)

        def _save_lerobot_episode(self,steps,success):
            outcome='success' if success else 'failure'
            return self._outcome_views[outcome].save(steps,success)

    return SplitCollector
