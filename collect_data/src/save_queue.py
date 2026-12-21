"""Bounded serial saving, reusing the original recorder's frame/schema/save code.

The original LeRobot encoder still uses spawned processes for the two cameras.
This queue only changes when finished episodes may be handed to that encoder.
"""

import json
import os
from pathlib import Path
import pickle
import queue
import threading
import traceback


class EpisodeSaveQueue:
    def __init__(self, save, logger, directory, max_pending=3, worker_nice=10):
        self.save = save
        self.logger = logger
        self.directory = Path(directory)
        self.max_pending = max_pending
        self.worker_nice = worker_nice
        self._lock = threading.RLock()
        self._queue = queue.Queue()
        self._pending = set()
        self._active = None
        self._failed = []
        self._closed = False
        self._thread = None

    @property
    def accepting(self):
        with self._lock:
            return not self._closed and not self._failed and len(self._pending) < self.max_pending

    def snapshot(self):
        with self._lock:
            return dict(pending=sorted(self._pending), active=self._active,
                        failed=list(self._failed), max_pending=self.max_pending)

    def _status(self):
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory/'status.json'
            temporary = path.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.snapshot(), ensure_ascii=False, indent=2)+'\n')
            os.replace(temporary, path)
        except OSError as exc:
            self.logger.error('Cannot write save-queue status: '+str(exc))

    def submit(self, episode_id, steps, success):
        with self._lock:
            if self._closed:
                raise RuntimeError('Episode save queue is closed')
            self._pending.add(episode_id)
            self._queue.put((episode_id, steps, success))
            self._status()
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name='episode-save-queue', daemon=True)
                self._thread.start()

    def _run(self):
        # Linux niceness is per thread. Leave ROS/UI/teleop at their original
        # priority; encoder children inherit this saving thread's lower priority.
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), self.worker_nice)
        except (AttributeError, OSError) as exc:
            self.logger.warning('Cannot lower background saving priority: '+str(exc))
        while True:
            item = self._queue.get()
            if item is None:
                self._queue.task_done()
                return
            episode_id, steps, success = item
            target = self.directory/f'episode_{episode_id:06d}.pkl'
            try:
                with self._lock:
                    self._active = episode_id
                    self._status()
                # Preserve the exact captured arrays before the non-transactional
                # LeRobot commit; keep this file if any later saving step fails.
                temporary = target.with_suffix('.pkl.tmp')
                target.parent.mkdir(parents=True, exist_ok=True)
                with temporary.open('wb') as handle:
                    pickle.dump(dict(episode_id=episode_id, steps=steps, success=success), handle, protocol=5)
                    handle.flush()
                    os.fsync(handle.fileno())
                os.replace(temporary, target)
                if self._failed:
                    raise RuntimeError('Previous save failed; preserved raw episode without appending to dataset')
                self.save(steps, success)
                target.unlink()
                label = 'success' if success else 'failure'
                self.logger.info(f'Saved {label} LeRobot episode {episode_id} ({len(steps)} steps).')
            except Exception as exc:
                failure = dict(episode_id=episode_id, error=str(exc), raw_path=str(target),
                               raw_preserved=target.is_file())
                with self._lock:
                    self._failed.append(failure)
                self.logger.error(f'Failed to save episode {episode_id}: {exc}')
                print(traceback.format_exc(), flush=True)
                print('[save_queue] '+('Failed episode retained at '+str(target) if target.is_file()
                      else 'Raw episode could not be preserved; check disk space and the error above.'), flush=True)
            finally:
                with self._lock:
                    self._pending.remove(episode_id)
                    self._active = None
                    self._status()
                # Release this large episode before waiting for another job.
                del item, steps
                self._queue.task_done()

    # The original main() joins node._save_thread before finalizing LeRobot.
    def is_alive(self):
        return self._thread is not None and not self._closed

    def join(self, timeout=None):
        with self._lock:
            if not self._closed:
                self._closed = True
                self._queue.put(None)
        if self._thread is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                raise TimeoutError('Episode save queue has not finished')


def queued_collector_class(base_class, directory, max_pending=3, worker_nice=10):
    class QueuedCollector(base_class):
        def __init__(self):
            super().__init__()
            self._writer = EpisodeSaveQueue(self._save_lerobot_episode, self.get_logger(), directory, max_pending, worker_nice)
            self._save_thread = self._writer
            type(self)._last_writer = self._writer

        def _start_episode(self):
            if not self.recording and not self._writer.accepting:
                state = self._writer.snapshot()
                reason = 'A previous save failed; raw files were retained. Exit and check the save log.' if state['failed'] else 'Save queue is full; wait for one episode to finish saving.'
                self.get_logger().error('Recording not started: '+reason)
                return
            # Reuse all original start checks, including timestamp-matched camera
            # metadata. The queue replaces only the previous-save exclusion.
            self.saving = False
            try:
                return super()._start_episode()
            finally:
                self.saving = bool(self._writer.snapshot()['pending'])

        def _finish_episode(self, success):
            if not self.recording:
                self.get_logger().warning('Finish trigger ignored; no active episode.')
                return
            minimum = int(self.get_parameter('min_episode_steps').value)
            if len(self.episode_steps) < minimum:
                self.get_logger().warning(f'Episode {self.episode_id} has {len(self.episode_steps)} steps; dropping because min_episode_steps={minimum}.')
                self.recording = False
                self.episode_steps = []
                return
            episode_id, steps = self.episode_id, self.episode_steps
            self.recording = False
            self.episode_steps = []
            self.episode_id += 1
            label = 'success' if success else 'failure'
            self.get_logger().info(f'Episode {episode_id} finished ({label}, {len(steps)} steps). Saving...')
            self.saving = True
            self._writer.submit(episode_id, steps, success)

    return QueuedCollector
