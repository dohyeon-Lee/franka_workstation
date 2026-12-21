"""Prefer the record event when GELLO emits multiple button edges together."""

from collections import deque
import time


class ButtonGuard:
    def __init__(self, window_s=0.08):
        self.window_s=window_s
        self.last_record=-float('inf')
        self.pending=deque()

    def receive(self,key,value,now=None):
        now=time.monotonic() if now is None else now
        if not value:
            return []
        if key=='record':
            self.last_record=now
            self.pending=deque(item for item in self.pending if now-item[2]>self.window_s)
            return [('record',value)]
        if now-self.last_record>self.window_s:
            self.pending.append((key,value,now))
        return []

    def drain(self,now=None):
        now=time.monotonic() if now is None else now
        ready=[]
        while self.pending and now-self.pending[0][2]>=self.window_s:
            key,value,_=self.pending.popleft()
            ready.append((key,value))
        return ready


def guarded_collector_class(base_class,window_s=0.08):
    class GuardedCollector(base_class):
        def __init__(self):
            self._input_guard=ButtonGuard(window_s)
            super().__init__()
            from std_msgs.msg import Bool
            self._topic_subscriptions.append(self.create_subscription(
                Bool,'/gello/switch/record',self._record_notice,10))
            self._button_guard_timer=self.create_timer(0.02,self._flush_buttons)

        def _record_notice(self,msg):
            self._input_guard.receive('record',msg.data)

        def _on_success_button(self,msg):
            self._input_guard.receive('success',msg.data)

        def _on_failure_button(self,msg):
            self._input_guard.receive('failed',msg.data)

        def _flush_buttons(self):
            for key,value in self._input_guard.drain():
                from std_msgs.msg import Bool
                callback=base_class._on_success_button if key=='success' else base_class._on_failure_button
                callback(self,Bool(data=value))
    return GuardedCollector
