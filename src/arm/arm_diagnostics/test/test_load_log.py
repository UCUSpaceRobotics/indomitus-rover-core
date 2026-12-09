"""Behaviour of the joint load CSV log.

What these guard against: a log that silently loses the last rows on exit,
overwrites an earlier run, or takes the arm down when the disk is not writable.
"""

import csv
import math
import os
import re

from arm_diagnostics.load_log import HEADER, JointLoadLog


def read_rows(path):
    with open(path, newline='') as f:
        return list(csv.reader(f))


def test_file_name_has_date_and_time(tmp_path):
    log = JointLoadLog(str(tmp_path))
    log.close()
    assert re.fullmatch(r'arm_log_\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d(-\d+)?\.csv',
                        os.path.basename(log.path))


def test_header_and_rows_are_written(tmp_path):
    log = JointLoadLog(str(tmp_path))
    log.write(1.5, 'arm_base_shoulder_joint', 0.25, -0.1, 12.5)
    log.write(1.51, 'arm_shoulder_forearm_joint', 1.0, 0.0, -3.0)
    log.close()

    rows = read_rows(log.path)
    assert rows[0] == HEADER
    assert rows[1] == ['1.500000', 'arm_base_shoulder_joint', '0.25', '-0.1', '12.5']
    assert rows[2][1] == 'arm_shoulder_forearm_joint'
    assert len(rows) == 3


def test_close_flushes_everything_still_queued(tmp_path):
    log = JointLoadLog(str(tmp_path))
    for i in range(2000):
        log.write(i * 0.01, 'j', 0.0, 0.0, float(i))
    log.close()
    assert len(read_rows(log.path)) == 2001


def test_runs_never_overwrite_each_other(tmp_path):
    first = JointLoadLog(str(tmp_path))
    second = JointLoadLog(str(tmp_path))   # same second -> same timestamp
    first.close()
    second.close()
    assert first.path != second.path
    assert len(os.listdir(tmp_path)) == 2


def test_missing_velocity_is_kept_as_nan(tmp_path):
    log = JointLoadLog(str(tmp_path))
    log.write(0.0, 'j', 0.1, float('nan'), 4.0)
    log.close()
    assert math.isnan(float(read_rows(log.path)[1][3]))


def test_creates_the_directory(tmp_path):
    log = JointLoadLog(str(tmp_path / 'a' / 'b'))
    log.close()
    assert os.path.isfile(log.path)


def test_write_error_is_reported_not_raised(tmp_path, monkeypatch):
    def refuse(*args, **kwargs):
        raise OSError('disk full')

    monkeypatch.setattr('arm_diagnostics.load_log.open', refuse, raising=False)
    errors = []
    log = JointLoadLog(str(tmp_path), on_error=errors.append)
    log.write(0.0, 'j', 0.0, 0.0, 0.0)   # must not raise
    log.close()

    assert log.failed is True
    assert len(errors) == 1
