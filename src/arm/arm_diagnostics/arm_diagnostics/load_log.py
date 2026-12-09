"""
One-CSV-per-run joint load log, written by a background thread.

Kept free of any ROS import so it can be unit-tested on its own. ``write()``
only puts a row on a queue and returns, so the caller (a ROS subscription
callback) never waits on the disk.
"""

import csv
import datetime
import os
import queue
import threading
import time

HEADER = ['time_s', 'joint', 'position_rad', 'velocity_rad_s', 'effort_Nm']

_FLUSH_PERIOD_S = 1.0


class JointLoadLog:
    """Appends (time, joint, position, velocity, effort) rows to a new CSV file.

    The file is named ``<prefix>_YYYY-MM-DD_HH-MM-SS.csv`` and never overwrites
    an existing one: a clash gets a ``-1``, ``-2`` ... suffix.
    """

    def __init__(self, directory, prefix='arm_log', on_error=None):
        self._dir = os.path.abspath(os.path.expanduser(directory))
        self._on_error = on_error
        self.failed = False

        os.makedirs(self._dir, exist_ok=True)

        stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        path = os.path.join(self._dir, '{}_{}.csv'.format(prefix, stamp))
        suffix = 1
        while os.path.exists(path):
            path = os.path.join(self._dir, '{}_{}-{}.csv'.format(prefix, stamp, suffix))
            suffix += 1
        self._path = path

        self._queue = queue.Queue()
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @property
    def path(self):
        return self._path

    def write(self, t_s, joint, position, velocity, effort):
        """Queue one row. Never blocks and never raises."""
        self._queue.put((
            '{:.6f}'.format(t_s), joint, position, velocity, effort))

    def close(self, timeout=5.0):
        """Write out everything still queued, then stop the thread."""
        self._running = False
        self._thread.join(timeout=timeout)

    # ── writer thread ────────────────────────────────────────────────────────

    def _run(self):
        try:
            self._write_loop()
        except OSError as exc:
            # A logger that kills the process it is observing is worse than no
            # logger: report once, then keep draining so the queue stays small.
            self.failed = True
            if self._on_error is not None:
                self._on_error(exc)
            while self._running or not self._queue.empty():
                try:
                    self._queue.get(timeout=0.2)
                except queue.Empty:
                    pass

    def _write_loop(self):
        with open(self._path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(HEADER)
            f.flush()
            last_flush = time.monotonic()
            while self._running or not self._queue.empty():
                try:
                    writer.writerow(self._queue.get(timeout=0.2))
                except queue.Empty:
                    pass
                if time.monotonic() - last_flush >= _FLUSH_PERIOD_S:
                    f.flush()
                    last_flush = time.monotonic()
            f.flush()
            os.fsync(f.fileno())
