"""EV6 HDA II long: cluster content the silenced ADAS ECU showed, rebuilt from stock 2026 EV6 drives.

Stock reference (safety word 0x7891, 218 segments): 0x162 SPEEDLIMIT/SPEEDLIMIT_FLASH/SIGNS relay FR_CMR_02_100ms
(99.4 % / 99.4 % / 100 % of time-aligned frames), 0x162 LEAD_DISTANCE == SCC_CONTROL ACC_ObjDist (97 %),
0x161 TARGET_DISTANCE == SCC_CONTROL bits 192:11 (99.4 %), 0x161 set-speed group per cruise state with a
0.6 s on / 0.4 s off blink during gas override, and 0x1E5 bits 30:2/32:3/80 while in reverse.
"""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.hyundai import ioniq5pe_long_sender as sender
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import CAR


def field(packer, message, payload, name):
  sig = packer.dbc.name_to_msg[message].sigs[name]
  raw = (int.from_bytes(payload, "little") >> sig.lsb) & ((1 << sig.size) - 1)
  return raw * sig.factor + sig.offset


class TestEV6HDA2Cluster(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("hyundai_canfd_generated")
    self.cp = SimpleNamespace(carFingerprint=CAR.KIA_EV6_2025)
    self.can = SimpleNamespace(ECAN=1, ACAN=0, CAM=2)

  def status(self, enabled=True, main=True, ev6=None, set_speed=40):
    out = SimpleNamespace(vCruiseCluster=set_speed / 0.621371)
    msgs = sender.create_ccnc_angle_long_status_messages(self.packer, self.cp, self.can, 7, enabled, main,
                                                         SimpleNamespace(leadDistanceBars=2), out, False,
                                                         True, True, ev6_cluster=ev6)
    for address, payload, _ in msgs:
      self.assertEqual(int.from_bytes(payload[:2], "little"), hkg_can_fd_checksum(address, None, bytearray(payload)))
    return {address: payload for address, payload, _ in msgs}

  def f161(self, msgs, name):
    return field(self.packer, "CCNC_0x161", msgs[0x161], name)

  def f162(self, msgs, name):
    return field(self.packer, "CCNC_0x162", msgs[0x162], name)

  def state(self, **kw):
    args = dict(camera_sign=None, override_frames=-1, enabled=True, v_ego=20.0, lead_distance=None, reverse=False)
    args.update(kw)
    return sender.ev6_cluster_state(**args)

  def test_without_cluster_state_bodies_are_unchanged(self):
    # PE and the previous EV6 output stay byte-identical when no EV6 cluster state is passed.
    plain = self.status()
    self.assertEqual(self.f162(plain, "SPEEDLIMIT"), 0)
    self.assertAlmostEqual(self.f162(plain, "LEAD_DISTANCE"), 204.6, places=3)
    self.assertEqual(self.f161(plain, "TARGET"), 3)

  def test_speed_limit_sign_relay(self):
    msgs = self.status(ev6=self.state(camera_sign=(25, 0, 0, 8, 2)))
    self.assertEqual(self.f162(msgs, "SPEEDLIMIT"), 25)
    self.assertEqual(self.f162(msgs, "SPEEDLIMIT_FLASH"), 2)
    self.assertEqual(self.f162(msgs, "SIGNS"), 8)  # STOP sign
    self.assertEqual(self.f162(self.status(ev6=self.state(camera_sign=(25, 0, 1, 0, 2))), "SPEEDLIMIT_FLASH"), 4)
    self.assertEqual(self.f162(self.status(ev6=self.state(camera_sign=(0, 1, 0, 0, 7))), "SPEEDLIMIT_FLASH"), 1)
    # No fresh camera frame: keep the neutral body (no sign, normal flash).
    stale = self.status(ev6=self.state(camera_sign=None))
    self.assertEqual((self.f162(stale, "SPEEDLIMIT"), self.f162(stale, "SPEEDLIMIT_FLASH")), (0, 2))

  def test_lead_distance(self):
    self.assertAlmostEqual(self.f162(self.status(ev6=self.state(lead_distance=11.8)), "LEAD_DISTANCE"), 11.8, places=3)
    self.assertAlmostEqual(self.f162(self.status(ev6=self.state(lead_distance=None)), "LEAD_DISTANCE"), 204.6, places=3)
    # A far lead never reads as "no lead".
    self.assertAlmostEqual(self.f162(self.status(ev6=self.state(lead_distance=300.0)), "LEAD_DISTANCE"), 204.5, places=3)

  def test_engaged_standby_off_states(self):
    names = ("SETSPEED", "SETSPEED_HUD", "TARGET", "DISTANCE_SPACING", "DISTANCE_CAR")
    engaged = self.status(ev6=self.state())
    self.assertEqual(tuple(self.f161(engaged, n) for n in names), (3, 2, 1, 1, 2))
    self.assertEqual(self.f161(engaged, "SETSPEED_SPEED"), 40)
    standby = self.status(enabled=False, ev6=self.state(enabled=False))
    self.assertEqual(tuple(self.f161(standby, n) for n in names), (1, 1, 0, 0, 1))
    self.assertAlmostEqual(self.f161(standby, "TARGET_DISTANCE"), 204.6, places=3)
    off = self.status(enabled=False, main=False, ev6=self.state(enabled=False))
    self.assertEqual(tuple(self.f161(off, n) for n in names), (0, 0, 0, 0, 0))
    self.assertEqual(self.f161(off, "SETSPEED_SPEED"), 255)

  def test_target_distance_matches_scc_control(self):
    for v in (0.0, 5.0, 13.4, 30.0):
      msgs = self.status(ev6=self.state(v_ego=v))
      scc = sender.create_ccnc_acc_control(self.packer, self.can, True, 0.0, False, False, False, 40.0, 1, 0.0, 0.0,
                                           False, v)
      self.assertAlmostEqual(self.f161(msgs, "TARGET_DISTANCE"), field(self.packer, "SCC_CONTROL", scc[1], "NEW_SIGNAL_15"),
                             places=3)

  def test_gas_override_blinks_set_speed_group(self):
    names = ("SETSPEED", "SETSPEED_HUD", "TARGET", "DISTANCE_SPACING", "DISTANCE_CAR", "SETSPEED_SPEED")
    for frames, expected in ((0, (3, 3, 1, 1, 2, 40)), (59, (3, 3, 1, 1, 2, 40)), (60, (0, 0, 0, 0, 2, 40)),
                             (99, (0, 0, 0, 0, 2, 40)), (100, (3, 3, 1, 1, 2, 40))):
      with self.subTest(frames=frames):
        msgs = self.status(ev6=self.state(override_frames=frames))
        self.assertEqual(tuple(self.f161(msgs, n) for n in names), expected)
        self.assertGreater(self.f161(msgs, "TARGET_DISTANCE"), 3.0)
    # Override only counts while engaged.
    self.assertEqual(self.state(enabled=False, override_frames=10).override_frames, -1)

  def test_reverse_status_bits(self):
    plain = sender._create_ccnc_reverse_status(CAR.KIA_EV6_2025, 1, 3, False)
    self.assertEqual(plain, sender._create_ccnc_adrv_message(CAR.KIA_EV6_2025, 0x1E5, 1, 3))
    address, payload, bus = sender._create_ccnc_reverse_status(CAR.KIA_EV6_2025, 1, 3, True)
    body = int.from_bytes(payload, "little")
    self.assertEqual(((body >> 30) & 3, (body >> 32) & 7, (body >> 80) & 1), (2, 2, 1))
    self.assertEqual((address, bus, payload[2]), (0x1E5, 1, 3))
    self.assertEqual(int.from_bytes(payload[:2], "little"), hkg_can_fd_checksum(0x1E5, None, bytearray(payload)))
    # Everything else is the neutral body.
    diff = bytes(a ^ b for a, b in zip(payload[2:], plain[1][2:]))
    self.assertEqual({i + 2 for i, b in enumerate(diff) if b}, {3, 4, 10})

  def test_periodic_output_carries_cluster_state(self):
    state = self.state(camera_sign=(35, 0, 0, 0, 2), lead_distance=20.0, reverse=True)
    out = SimpleNamespace(vCruiseCluster=64)
    msgs = sender.create_ccnc_adrv_messages(self.packer, self.cp, self.can, 10, True, True, SimpleNamespace(leadDistanceBars=2),
                                            out, False, True, True, False, False, ev6_cluster=state)
    by_addr = {address: payload for address, payload, _ in msgs}
    self.assertEqual(field(self.packer, "CCNC_0x162", by_addr[0x162], "SPEEDLIMIT"), 35)
    self.assertEqual((int.from_bytes(by_addr[0x1E5], "little") >> 80) & 1, 1)


if __name__ == "__main__":
  unittest.main()
