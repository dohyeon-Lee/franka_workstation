"""Bridge real terminal input and the UI's local-exit request to the same stdin.

The original collector still handles Enter, saving and finalization. A UI exit
explicitly selects local-only shutdown; only then is its upload prompt answered
N. Keyboard-only use retains the original interactive upload question.
"""
import codecs
import os
from pathlib import Path
import re
import sys
import threading


class CollectorConsole:
    def __init__(self, process, log_path, terminal_in=None, terminal_out=None):
        self.process = process
        self.terminal_in = sys.stdin if terminal_in is None else terminal_in
        self.terminal_out = sys.stdout if terminal_out is None else terminal_out
        self.log = Path(log_path).open('w', buffering=1)
        self.lock = threading.RLock()
        self.finish_requested = threading.Event()
        self.ready = threading.Event()
        self.local_only = self.upload_prompt = self.upload_answered = False
        self.output_thread = threading.Thread(target=self._output, daemon=True)
        self.input_thread = threading.Thread(target=self._input, daemon=True)

    def start(self):
        self.output_thread.start()
        self.input_thread.start()

    def _send(self, text):
        try:
            if self.process.poll() is None and not self.process.stdin.closed:
                self.process.stdin.write(text)
                self.process.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass

    def request_finish(self, local_only=False):
        with self.lock:
            self.local_only = self.local_only or local_only
            if self.upload_prompt:
                if self.local_only and not self.upload_answered:
                    self._send('n\n')
                    self.upload_answered = True
            elif not self.finish_requested.is_set():
                self._send('\n')
            self.finish_requested.set()

    def _input(self):
        try:
            while self.process.poll() is None:
                line = self.terminal_in.readline()
                with self.lock:
                    if line == '':
                        self.finish_requested.set()
                        self.process.stdin.close()  # Preserve original EOF behavior.
                        return
                    # The collector's first input() ends recording; subsequent
                    # terminal lines answer its unmodified upload question.
                    self.finish_requested.set()
                    self._send(line)
        except (OSError, ValueError, BrokenPipeError):
            return

    def _output(self):
        decoder = codecs.getincrementaldecoder('utf-8')('replace')
        tail = ''
        try:
            while True:
                block = os.read(self.process.stdout.fileno(), 65536)
                if not block:
                    break
                text = decoder.decode(block)
                self.log.write(text)
                self.terminal_out.write(text)
                self.terminal_out.flush()
                tail = (tail+text)[-4096:]
                if 'State keys:' in tail:
                    self.ready.set()
                if re.search(r"Upload dataset .* to HuggingFace Hub\? \[y/N\]", tail):
                    with self.lock:
                        self.upload_prompt = True
                        if self.local_only and not self.upload_answered:
                            self._send('n\n')
                            self.upload_answered = True
        finally:
            self.log.flush()

    def close(self):
        self.output_thread.join(timeout=3)
        if not self.output_thread.is_alive():
            self.log.close()
            self.process.stdout.close()
        try:
            self.process.stdin.close()
        except (BrokenPipeError, OSError):
            pass

