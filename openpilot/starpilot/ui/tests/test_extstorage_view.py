"""The external drive's UI text never says safe to unplug unless the service says the drive is unmounted."""
from openpilot.starpilot.ui import extstorage_view as v
from openpilot.starpilot.ui.extstorage_view import DriveStatus, describe


def status(state, **kw):
  return {'version': 1, 'monotonic': 100.0, 'state': state, 'message': '', 'safe_to_unplug': False, 'mounted': True,
          'pending_segments': 0, 'active_segment': None, 'behind_bytes': 0, 'free_bytes': 812e9, 'total_bytes': 931e9,
          'last_copy': None, 'warnings': [], **kw}


def test_no_status_means_unknown_and_never_safe():
  view = describe(None, 0)
  assert view.title == 'status unknown' and not view.safe and not view.can_eject and view.tone == v.NONE


def test_copying_shows_what_is_left_and_can_eject():
  view = describe(status('copying', pending_segments=3, behind_bytes=410e6), 100)
  assert (view.tone, view.title, view.detail) == (v.BUSY, 'copying', '3 segments left, 410 mb')
  assert view.can_eject and not view.safe and view.space == '812 gb free of 931 gb'


def test_streaming_while_driving_is_up_to_date():
  view = describe(status('up_to_date', active_segment='x--0'), 100)
  assert (view.tone, view.title, view.detail) == (v.OK, 'up to date', 'copying as it records')


def test_parked_and_ejected_are_safe_and_cannot_eject_again():
  for state in ('parked', 'ejected', 'low_battery'):
    view = describe(status(state, safe_to_unplug=True, mounted=False), 100)
    assert view.safe and not view.can_eject and view.title in ('safe to unplug', 'paused')


def test_problems_are_red_or_amber():
  assert describe(status('full'), 100).tone == v.BAD
  assert describe(status('error', message='Drive error: I/O'), 100).detail == 'drive error: i/o'
  assert describe(status('wrong_fs', mounted=False, message='Format the drive as ext4 (it is exfat)'), 100).tone == v.BAD
  assert describe(status('removed_unsafely', mounted=False), 100).tone == v.WARN
  assert describe(status('busy'), 100).tone == v.WARN


def test_warnings_turn_a_good_state_amber_and_are_explained():
  view = describe(status('up_to_date', warnings=['disconnecting']), 100)
  assert view.tone == v.WARN and 'more power' in view.warnings[0]


def test_last_copy_is_relative_to_the_status_clock():
  assert describe(status('up_to_date', last_copy=100 - 125), 100).last_copy == '2 min ago'
  assert describe(status('up_to_date', last_copy=99), 100).last_copy == 'just now'


def test_sizes():
  assert v.size(931e9) == '931 gb' and v.size(1.5e12) == '1.5 tb' and v.size(4.2e9) == '4.2 gb' and v.size(None) == ''


def test_status_is_read_at_most_every_half_second_and_after_eject(monkeypatch):
  reads, now = [], [0.0]
  cache = DriveStatus(read=lambda: reads.append(1) or status('up_to_date'), clock=lambda: now[0])
  cache.view()
  cache.view()
  now[0] = 0.6
  cache.view()
  assert len(reads) == 2
  monkeypatch.setattr(v, 'request_eject', lambda: None)
  cache.eject()
  cache.view()
  assert len(reads) == 3
