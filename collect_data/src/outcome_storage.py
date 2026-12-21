"""Route the unchanged frame serializer into independent outcome datasets."""
import json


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
            result=base_class._save_lerobot_episode(self,steps,success)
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
