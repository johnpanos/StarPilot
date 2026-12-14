"""Interrupting the SSD copier at any write and restarting it always ends with the same, verified drive."""
import hashlib
import json
import os
import random
import shutil
from pathlib import Path

import pytest

from openpilot.starpilot.system import extstorage
from openpilot.starpilot.system.extstorage import Mirror

SEG = '00000010--0123456789--{}'
BUDGET = 700  # small, so files take several passes and there are more points to interrupt
RISKY = ('sendfile', 'rename', 'replace', 'fsync', 'truncate')


class Crash(Exception):
  pass


class Clock:
  def __init__(self):
    self.t = 0.0

  def __call__(self):
    return self.t


@pytest.fixture(autouse=True)
def roomy_drive(monkeypatch):
  monkeypatch.setattr(Mirror, 'free_pct', lambda self: 50.0)


def blob(seed: int, n: int) -> bytes:
  return random.Random(seed).randbytes(n)


def timeline(src: Path):
  """Source changes between copier passes: finished segments, one recording and growing, events arriving."""
  events = src.parent / extstorage.EVENTS_NAME

  def write(seg, files, locked):
    path = src / seg
    path.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():
      with open(path / name, 'ab') as f:
        f.write(data)
    if locked:
      (path / 'rlog.lock').touch()
    else:
      (path / 'rlog.lock').unlink(missing_ok=True)

  def event(n):
    with open(events, 'a') as f:
      f.write(f'{{"id": "{n}", "segment": "{SEG.format(n % 3)}"}}\n')

  def start():
    write(SEG.format(0), {'rlog.zst': blob(1, 1500), 'qlog.zst': blob(2, 300)}, False)
    write(SEG.format(1), {'rlog.zst': blob(3, 900), 'fcamera.hevc': blob(4, 2100)}, False)
    write(SEG.format(2), {'rlog.zst': blob(5, 400), 'fcamera.hevc': blob(6, 600)}, True)
    event(0)

  def grow():
    write(SEG.format(2), {'rlog.zst': blob(7, 500), 'fcamera.hevc': blob(8, 800)}, True)
    event(1)

  def finish():
    write(SEG.format(2), {'rlog.zst': blob(9, 100)}, False)
    event(2)

  return [start, grow, lambda: None, finish]


def converge(src: Path, root: Path, clock: Clock, actions: list) -> None:
  mirror = Mirror(src, root, clock=clock)
  mirror.open()
  for action in actions:
    action()
    clock.t += 1
    mirror.step(BUDGET)
  for _ in range(100):
    if not mirror.unsynced() and not mirror.events_pending():
      return
    clock.t += 1
    mirror.step(BUDGET)
  raise AssertionError('copier did not finish')


def check(src: Path, root: Path) -> None:
  segments = sorted(p.name for p in src.iterdir())
  dst = root / 'realdata'
  assert sorted(p.name for p in dst.iterdir()) == segments, 'leftover partial copies or missing segments'
  for seg in segments:
    files = sorted(p.name for p in (src / seg).iterdir() if not p.name.endswith('.lock'))
    assert sorted(p.name for p in (dst / seg).iterdir()) == sorted([*files, extstorage.SUMS_NAME])
    sums = {}
    for line in (dst / seg / extstorage.SUMS_NAME).read_text().splitlines():
      digest, name = line.split('  ')
      sums[name] = digest
    for name in files:
      data = (dst / seg / name).read_bytes()
      assert data == (src / seg / name).read_bytes(), f'{seg}/{name} differs'
      assert sums[name] == hashlib.sha256(data).hexdigest()
  synced = (root / 'synced.txt').read_text().splitlines()
  assert sorted(synced) == segments and len(set(synced)) == len(synced), synced
  assert (root / 'events.jsonl').read_bytes() == (src.parent / extstorage.EVENTS_NAME).read_bytes()


def counting(monkeypatch, crash_at: int | None):
  calls = [0]
  for name in RISKY:
    real = getattr(os, name)

    def wrapped(*args, _real=real, **kwargs):
      calls[0] += 1
      if calls[0] == crash_at:
        raise Crash()
      return _real(*args, **kwargs)
    monkeypatch.setattr(os, name, wrapped)
  return calls


def fresh(tmp_path: Path, n: int) -> tuple[Path, Path]:
  base = tmp_path / str(n)
  src, root = base / 'realdata', base / 'ssd'
  src.mkdir(parents=True)
  root.mkdir()
  return src, root


def test_a_clean_run_copies_and_verifies_everything(tmp_path):
  src, root = fresh(tmp_path, 0)
  converge(src, root, Clock(), timeline(src))
  check(src, root)


def test_interrupting_any_write_and_restarting_ends_with_the_same_drive(tmp_path, monkeypatch):
  src, root = fresh(tmp_path, 0)
  with monkeypatch.context() as m:
    calls = counting(m, None)
    converge(src, root, Clock(), timeline(src))
  total = calls[0]
  assert total >= 40  # the run really exercises many write points

  for crash_at in range(1, total + 1):
    src, root = fresh(tmp_path, crash_at)
    clock, actions = Clock(), timeline(src)
    done = 0
    with monkeypatch.context() as m:
      counting(m, crash_at)
      try:
        mirror = Mirror(src, root, clock=clock)
        mirror.open()
        for action in actions:
          action()
          done += 1
          clock.t += 1
          mirror.step(BUDGET)
      except Crash:
        pass
    # Restart: a new copier over the same drive, while the source carries on.
    converge(src, root, clock, actions[done:])
    check(src, root)


def test_a_torn_synced_line_is_dropped_and_that_segment_copied_again(tmp_path):
  src, root = fresh(tmp_path, 0)
  converge(src, root, Clock(), timeline(src))
  synced = root / 'synced.txt'
  lines = synced.read_text().splitlines()
  synced.write_text('\n'.join(lines[:-1]) + '\n' + lines[-1][:-1])  # "...--2" cut to "...--"
  shutil.rmtree(root / 'realdata' / lines[-1])
  converge(src, root, Clock(), [])
  check(src, root)


def test_events_appended_but_not_recorded_are_not_duplicated(tmp_path):
  src, root = fresh(tmp_path, 0)
  converge(src, root, Clock(), timeline(src))
  events = root / 'events.jsonl'
  with open(events, 'ab') as f:  # an append whose offset was never saved
    f.write(b'{"id": "2", "segment": "x"}\n')
  converge(src, root, Clock(), [])
  check(src, root)


def test_a_corrupted_copy_is_caught_by_its_checksum_and_redone(tmp_path, monkeypatch):
  src, root = fresh(tmp_path, 0)
  real, flipped = Mirror._copy_file, []

  def corrupting(self, seg, name, src_file, st, out_dir, budget):
    n = real(self, seg, name, src_file, st, out_dir, budget)
    if n and not flipped:  # flip one byte of the first copy, as a bad write would
      with open(out_dir / name, 'r+b') as f:
        first = f.read(1)
        f.seek(0)
        f.write(bytes([first[0] ^ 0xFF]))
      flipped.append(name)
    return n
  monkeypatch.setattr(Mirror, '_copy_file', corrupting)
  converge(src, root, Clock(), timeline(src))
  assert flipped
  check(src, root)


def test_a_segment_that_never_verifies_is_skipped_after_three_tries(tmp_path, monkeypatch):
  src, root = fresh(tmp_path, 0)
  timeline(src)[0]()
  mirror = Mirror(src, root, clock=Clock())
  mirror.open()
  real = extstorage.sha256
  monkeypatch.setattr(extstorage, 'sha256', lambda p: 'bad' if str(p).startswith(str(root)) and SEG.format(1) in str(p) else real(p))
  for _ in range(20):
    mirror.step(10_000)
  assert SEG.format(1) not in mirror.synced and SEG.format(0) in mirror.synced
  assert mirror._failures[SEG.format(1)] == extstorage.MAX_VERIFY_FAILURES
  assert not (root / 'realdata' / f'{SEG.format(1)}.partial').exists()


def test_a_drive_from_the_previous_version_keeps_its_events(tmp_path):
  src, root = fresh(tmp_path, 0)
  converge(src, root, Clock(), timeline(src))
  state = root / 'events.offset'
  data = json.loads(state.read_text())
  state.write_text(json.dumps({'ino': data['ino'], 'offset': data['offset']}))  # saved before 'dst' existed
  converge(src, root, Clock(), [])
  check(src, root)
