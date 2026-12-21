"""Remove the tail from captured steps before any serializer or encoder runs."""
import math


def trim_collector_class(base_class, seconds):
    if not math.isfinite(seconds) or seconds<0:
        raise ValueError('saving.trim_tail_s must be finite and nonnegative')

    class TrimmedCollector(base_class):
        def _finish_episode(self,success):
            if self.recording and seconds:
                fps=float(self.get_parameter('fps').value)
                removed=int(math.ceil(seconds*fps))
                count=len(self.episode_steps)
                self.episode_steps=self.episode_steps[:max(0,count-removed)]
                if len(self.episode_steps)<int(self.get_parameter('min_episode_steps').value):
                    self.recording=False
                    self.episode_steps=[]
                    self.get_logger().warning(
                        f'Episode {self.episode_id} discarded after tail trim: '
                        f'{count} captured steps, last {seconds:g}s excluded; no usable steps remain.')
                    return
                self.get_logger().info(
                    f'Episode {self.episode_id} tail trim: excluded last {removed} steps '
                    f'({seconds:g}s); keeping {len(self.episode_steps)} steps.')
            return super()._finish_episode(success)

    return TrimmedCollector
