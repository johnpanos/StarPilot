from dataclasses import dataclass

import numpy as np
from opendbc.car import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import CAR
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

NO_DISTANCE = 204.6  # m, "no value" in the 0.1 m distance fields (0x161 TARGET_DISTANCE, 0x162 LEAD_DISTANCE, ACC_ObjDist)
# While the driver overrides with the gas, the stock EV6 ADAS ECU blinks the set-speed group of 0x161:
# shown for 0.6 s, hidden for 0.4 s (100 Hz control frames).
OVERRIDE_BLINK_PERIOD = 100
OVERRIDE_BLINK_ON = 60


@dataclass(frozen=True)
class EV6ClusterState:
  """Cluster/HUD content the stock EV6 HDA II ADAS ECU puts in 0x161/0x162/0x1E5.

  Decoded from stock 2026 EV6 drives (safety word 0x7891): 0x162 SPEEDLIMIT/SPEEDLIMIT_FLASH/SIGNS relay the front
  camera's FR_CMR_02_100ms, 0x162 LEAD_DISTANCE equals SCC_CONTROL ACC_ObjDist, 0x161 TARGET_DISTANCE equals
  SCC_CONTROL bits 192:11, and 0x1E5 sets three bits while in reverse.
  """
  override_frames: int = -1           # 100 Hz frames since the gas override began; -1 = no override
  desired_distance: float = NO_DISTANCE
  lead_distance: float | None = None  # same lead as ACC_ObjDist; None = no lead
  sign_speed: int | None = None       # ISLW_SpdCluMainDis; None = no fresh camera frame (keep the neutral body)
  sign_flash: int = 2
  sign_extra: int = 0
  reverse: bool = False


def ccnc_desired_headway(enabled: bool, v_ego: float) -> float:
  """Desired following distance sent in SCC_CONTROL bits 192:11 (and mirrored to 0x161 TARGET_DISTANCE)."""
  return min(max(round(1.625 * max(v_ego, 0.0), 1), 3.5), NO_DISTANCE) if enabled else NO_DISTANCE


def ev6_sign_flash(speed_warning: int, system_status: int, option_status: int) -> int:
  """0x162 SPEEDLIMIT_FLASH from FR_CMR_02_100ms: 4 overspeed, 1 sign system unavailable, 2 normal."""
  if speed_warning == 1:
    return 4
  return 1 if system_status != 0 or option_status == 7 else 2


def ev6_cluster_state(camera_sign, override_frames: int, enabled: bool, v_ego: float,
                      lead_distance: float | None, reverse: bool) -> EV6ClusterState:
  """camera_sign: (ISLW_SpdCluMainDis, ISLW_SysSta, ISLA_SpdWrn, ISLA_AddtnlSign, ISLA_OptUsmSta) or None when stale."""
  sign = {}
  if camera_sign is not None:
    speed, system_status, speed_warning, extra, option_status = camera_sign
    sign = dict(sign_speed=int(speed), sign_flash=ev6_sign_flash(speed_warning, system_status, option_status),
                sign_extra=int(extra))
  return EV6ClusterState(override_frames=override_frames if enabled else -1,
                         desired_distance=ccnc_desired_headway(enabled, v_ego),
                         lead_distance=lead_distance, reverse=reverse, **sign)

def _set_value(msg: bytearray, sig, ival: int) -> None:
  i = sig.lsb // 8
  bits = sig.size
  if sig.size < 64:
    ival &= (1 << sig.size) - 1
  while 0 <= i < len(msg) and bits > 0:
    shift = sig.lsb % 8 if (sig.lsb // 8) == i else 0
    size = min(bits, 8 - shift)
    mask = ((1 << size) - 1) << shift
    msg[i] &= ~mask
    msg[i] |= (ival & ((1 << size) - 1)) << shift
    bits -= size
    ival >>= size
    i = i + 1 if sig.is_little_endian else i - 1

def _create_angle_adas_cmd_msg(packer, CAN, apply_angle: float, lat_active: bool, torque_reduction_gain: float):
  values = {
    "ADAS_ActvACISta": 0,
    "ADAS_ActvACILvl2Sta": 2 if lat_active else 1,
    "ADAS_StrAnglReqVal": apply_angle,
    "ADAS_ACIAnglTqRedcGainVal": torque_reduction_gain if lat_active else 0.0,
    "FCA_ESA_ActvSta": 0,
    "FCA_ESA_TqBstGainVal": 0.0,
  }
  return packer.make_can_msg("LFA_ALT", CAN.ECAN, values)

def create_angle_adas_cmd(packer, CAN, apply_angle: float, lat_active: bool, torque_reduction_gain: float):
  return _create_angle_adas_cmd_msg(packer, CAN, apply_angle, lat_active, torque_reduction_gain)

def create_inactive_angle_steering_messages(packer, CAN, steering_angle: float):

  neutral = packer.make_can_msg("LFA", CAN.ECAN, {"LKA_OptUsmSta": 2, "LKA_SysIndReq": 1,
                                               "StrTqReqVal": 0, "Damping_Gain": 100})
  return [neutral, create_angle_adas_cmd(packer, CAN, steering_angle, False, 0.0)]


def create_ev6_lfa_status(packer, CAN, lat_active: bool):
  # EV6 HDA II ADAS ECU sends 0x12A at 100 Hz in every gear as status only (no torque request):
  # LKA_SysIndReq 1 standby / 2 active, ELK_SymbDisp 1.
  return packer.make_can_msg("LFA", CAN.ECAN, {"LKA_SysIndReq": 2 if lat_active else 1, "ELK_SymbDisp": 1})


def create_ccnc_blindspot_status_messages(packer, CP, CAN, counter, left_blindspot=False, right_blindspot=False,
                                           left_escalated=False, right_escalated=False, drive_gear=False,
                                           left_warning_lamp=False, right_warning_lamp=False,
                                           left_sound_active=False, right_sound_active=False, reverse=False):
  left_state = 2 if left_blindspot and left_escalated else (1 if left_blindspot else 0)
  right_state = 2 if right_blindspot and right_escalated else (1 if right_blindspot else 0)
  left_osm_state = 2 if left_warning_lamp else 1 if left_state == 1 else 0
  right_osm_state = 2 if right_warning_lamp else 1 if right_state == 1 else 0
  desired_fields = {
    "BCW_IndSta": 1,
    "BCA_OnOffEquip2Sta": 2,
    "BCA_Sta": int(drive_gear),
    "BCW_LtIndSta": left_state,
    "BCW_RtIndSta": right_state,
    "BCW_LtSndWrngSta": int(left_sound_active),
    "BCW_RtSndWrngSta": int(right_sound_active),
    "OSMrrLamp_LtIndSta": left_osm_state,
    "OSMrrLamp_RtIndSta": right_osm_state,
  }

  return [
    _create_ccnc_adrv_message_with_signals(
      packer, CP, CAN, 0x1BA, counter, "ADAS_CMD_50_50ms", desired_fields,
    ),

    _create_ccnc_reverse_status(CP.carFingerprint, CAN.ECAN, counter, reverse),
  ]


def _create_ccnc_reverse_status(car_fingerprint, bus: int, counter: int, reverse: bool) -> CanData:
  msg = _create_ccnc_adrv_message(car_fingerprint, 0x1E5, bus, counter)
  if not reverse:
    return msg
  # Stock EV6 HDA II in reverse gear: bits 30:2 = 2, 32:3 = 2 and bit 80 set (gear-R crosstab of stock 0x1E5).
  d = bytearray(msg.dat)
  d[3] |= 0x80
  d[4] |= 0x02
  d[10] |= 0x01
  crc = hkg_can_fd_checksum(0x1E5, None, d)
  d[0], d[1] = crc & 0xFF, (crc >> 8) & 0xFF
  return CanData(0x1E5, bytes(d), bus)

def create_ccnc_adrv_messages(packer, CP, CAN, frame, enabled, main_cruise_enabled, hud, out, is_metric,
                              steering_available, steering_active, left_blindspot, right_blindspot,
                              drive_gear=False,
                              hba_icon=0,
                              left_escalated=False, right_escalated=False,
                              left_warning_lamp=False, right_warning_lamp=False,
                              left_sound_active=False, right_sound_active=False,
                              ev6_cluster: EV6ClusterState | None = None):
  ret = [
    _create_ccnc_adrv_message(CP.carFingerprint, address, CAN.ECAN, frame // period)
    for address, period in _CCNC_ADRV_PERIODS[CP.carFingerprint].items() if frame % period == 0
  ]
  if frame % 5 == 0:
    ret.extend(create_ccnc_angle_long_status_messages(
      packer, CP, CAN, frame // 5, enabled, main_cruise_enabled, hud, out, is_metric,
      steering_available, steering_active, hba_icon, ev6_cluster=ev6_cluster,
    ))
    ret.extend(create_ccnc_blindspot_status_messages(
      packer, CP, CAN, frame // 5, left_blindspot, right_blindspot, left_escalated, right_escalated,
      drive_gear,
      left_warning_lamp, right_warning_lamp, left_sound_active, right_sound_active,
      reverse=ev6_cluster is not None and ev6_cluster.reverse,
    ))
  return ret

_CCNC_ADRV_TEMPLATES = {CAR.HYUNDAI_IONIQ_5_PE: {
  352: bytes.fromhex('0000000000000000fffc0100a8001000'),
  474: bytes.fromhex('0000002200010000000000000000000000000000000000000000000000000000'),
  490: bytes.fromhex('000000080000000000000000000000ff000000000000000000000000000f0f00'),
  512: bytes.fromhex('00000014401b0000'),
  837: bytes.fromhex('0000001500560000'),
  353: bytes.fromhex('0000000000000000c0fff0c003000040000000000000000000ff000000000000'),
  354: bytes.fromhex('0000002700000000c0ff00000000000000000000000000000000000000000000'),
  442: bytes.fromhex('00000000000000880200000000000000000100000000000f'),
  485: bytes.fromhex('00000000000000000000220200000080'),
  480: bytes.fromhex('00000002000000000000000000000000'),
  908: bytes.fromhex('000000f79f000000000000000000000000000000000000000000000000000000'),
}, CAR.KIA_EV6_2025: {
  # EV6 HDA II ADAS ECU (CV1 FBL6 1.00 1.03 250923), most common stock payloads from 2026 EV6 drives.
  # Same as PE except 0x1DA byte 5, 0x200 bytes 3/5 and 0x1BA bytes 8/23; 0x162 keeps SPEEDLIMIT 0.
  352: bytes.fromhex('0000000000000000fffc0100a8001000'),
  474: bytes.fromhex('0000002200310000000000000000000000000000000000000000000000000000'),
  490: bytes.fromhex('000000080000000000000000000000ff000000000000000000000000000f0f00'),
  512: bytes.fromhex('0000000c401a0000'),
  837: bytes.fromhex('0000001500560000'),
  353: bytes.fromhex('0000000000000000c0fff0c003000040000000000000000000ff000000000000'),
  354: bytes.fromhex('0000002700000000c0ff00000000000000000000000000000000000000000000'),
  442: bytes.fromhex('0000000000000088020000000000000000010000000000ff'),
  485: bytes.fromhex('00000000000000000000220200000080'),
  480: bytes.fromhex('00000002000000000000000000000000'),
  908: bytes.fromhex('000000f79f000000000000000000000000000000000000000000000000000000'),
}}

_PE_PERIODS = {352: 2, 474: 100, 490: 5, 512: 5, 837: 20, 480: 5, 908: 20}
_CCNC_ADRV_PERIODS = {CAR.HYUNDAI_IONIQ_5_PE: _PE_PERIODS, CAR.KIA_EV6_2025: _PE_PERIODS}

def _create_ccnc_adrv_message(car_fingerprint, address: int, bus: int, counter: int) -> CanData:
  d = bytearray(_CCNC_ADRV_TEMPLATES[car_fingerprint][address])
  d[2] = counter & 0xFF
  crc = hkg_can_fd_checksum(address, None, d)
  d[0] = crc & 0xFF
  d[1] = (crc >> 8) & 0xFF
  return CanData(address, bytes(d), bus)

def _set_ccnc_message_signals(packer, message_name: str, dat: bytearray, values: dict) -> None:
  dbc_msg = packer.dbc.name_to_msg[message_name]
  for name, value in values.items():
    sig = dbc_msg.sigs[name]
    ival = int(np.floor((value - sig.offset) / sig.factor + 0.5))
    if ival < 0:
      ival = (1 << sig.size) + ival
    _set_value(dat, sig, ival)

def _create_ccnc_adrv_message_with_signals(packer, CP, CAN, address: int, counter: int,
                                            message_name: str, values: dict) -> CanData:
  msg = _create_ccnc_adrv_message(CP.carFingerprint, address, CAN.ECAN, counter)
  dat = bytearray(msg.dat)

  _set_ccnc_message_signals(packer, message_name, dat, values)
  crc = hkg_can_fd_checksum(address, None, dat)
  dat[0] = crc & 0xFF
  dat[1] = (crc >> 8) & 0xFF
  return CanData(address, bytes(dat), CAN.ECAN)

def create_ccnc_acc_control(packer, CAN, enabled: bool, accel: float,
                            stop_request: bool, cruise_standstill: bool, gas_override: bool, set_speed: float,
                            main_mode_acc: int, lead_distance: float, lead_rel_speed: float, lead_visible: bool,
                            v_ego: float, jerk_lower: float = 0.7, jerk_upper: float = 0.7, scc_status: int = 0):
  accel = float(np.clip(accel, -3.5, 2.0))
  if not enabled or gas_override or stop_request:
    accel = 0.0

  lead_visible = bool(enabled and lead_visible)
  desired_headway = ccnc_desired_headway(enabled, v_ego)
  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": int(bool(main_mode_acc)),
    "StopReq": 1 if stop_request and enabled else 0,
    "CRUISE_STANDSTILL": 1 if cruise_standstill and stop_request and enabled else 0,
    "aReqValue": accel,
    "aReqRaw": accel,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk_lower if enabled else 1.0,
    "JerkUpperLimit": jerk_upper if enabled else 3.0,
    "ACC_ObjDist": float(np.clip(lead_distance, 0.0, 204.7)) if lead_visible else 204.6,
    "ACC_ObjRelSpd": float(np.clip(lead_rel_speed, -16.4, 34.7)) if lead_visible else 34.6,
    "ObjValid": 0 if lead_visible else 1,
    "OBJ_STATUS": 2 if enabled and lead_visible else 0,
    "NEW_SIGNAL_15": desired_headway,
    "SET_ME_2": 4,
    "SET_ME_3": 3,
    "SET_ME_TMP_64": 0x64,

    "DISTANCE_SETTING": 7 if enabled else 0,
    # Byte 7 (DBC ZEROS_7). The stock EV6 HDA II ADAS ECU never sends 0 here (1, sometimes 3), and with 0 the
    # EV6 ESC reports TCS.ACCEnable=3 (ACC unavailable). PE keeps 0.
    "ZEROS_7": scc_status,
  }

  address, payload, bus = packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)
  dat = bytearray(payload)

  dat[13] = (dat[13] & ~0x30) | ((2 if lead_visible else 0) << 4)
  dat[0:2] = hkg_can_fd_checksum(address, None, dat).to_bytes(2, "little")
  return CanData(address, bytes(dat), bus)

def create_ccnc_angle_long_status_messages(packer, CP, CAN, counter: int, enabled: bool = False,
                                         main_cruise_enabled: bool = False, hud=None, out=None,
                                         is_metric: bool = True, steering_available: bool = False,
                                         steering_active: bool = False, hba_icon: int = 0,
                                         ev6_cluster: EV6ClusterState | None = None) -> list[CanData]:
  cruise_speed = round(out.vCruiseCluster * (1 if is_metric else CV.KPH_TO_MPH)) if out is not None else 0
  display_speed = (40 if is_metric else 25) if cruise_speed > (145 if is_metric else 90) else max(cruise_speed, 0)
  main_standby = bool(main_cruise_enabled and not enabled)
  values_161 = {
    "FCA_ICON": 1,
    "FCA_ALT_ICON": 0,
    "FCA_IMAGE": 0,
    "ALERTS_1": 0,
    "ALERTS_2": 0,
    "ALERTS_3": 0,
    "ALERTS_4": 0,
    "ALERTS_5": 0,
    "SOUNDS_1": 0,
    "SOUNDS_2": 0,
    "SOUNDS_3": 0,
    "SOUNDS_4": 0,
    "LFA_ICON": (2 if steering_active else 1) if steering_available else 0,
    "HBA_ICON": hba_icon if hba_icon in (1, 2) else 0,
    "HDA_ICON": 2 if enabled else 1 if main_standby else 0,
    "TARGET": 3 if enabled else 0,
    "SETSPEED": 3 if enabled else 1 if main_standby else 0,
    "SETSPEED_HUD": 2 if enabled else 1 if main_standby else 0,
    "SETSPEED_SPEED": display_speed if enabled or main_standby else 255,
    "DISTANCE": hud.leadDistanceBars if enabled and hud is not None else 0,
    "DISTANCE_SPACING": 3 if enabled or main_standby else 0,
    "DISTANCE_CAR": 2 if enabled else 1 if main_standby else 0,
  }
  values_162 = {fault: 0 for fault in (
    "FAULT_FSS", "FAULT_FCA", "FAULT_LSS", "FAULT_SLA", "FAULT_HDA", "FAULT_DAS", "FAULT_LFA", "FAULT_DAW",
    "FAULT_HBA", "FAULT_ESS",
  )}
  values_162["VIBRATE"] = 0
  if ev6_cluster is not None:
    _apply_ev6_cluster(values_161, values_162, ev6_cluster, enabled, main_standby)
  return [
    _create_ccnc_adrv_message_with_signals(packer, CP, CAN, 0x161, counter, "CCNC_0x161", values_161),
    _create_ccnc_adrv_message_with_signals(packer, CP, CAN, 0x162, counter, "CCNC_0x162", values_162),
  ]

def _apply_ev6_cluster(values_161: dict, values_162: dict, ev6: EV6ClusterState, enabled: bool, main_standby: bool) -> None:
  """Stock EV6 HDA II 0x161 gap graphic / set-speed group and 0x162 sign + lead relay (see EV6ClusterState).

  Stock 0x161 states (SETSPEED, SETSPEED_HUD, TARGET, DISTANCE_SPACING):
    engaged 3/2/1/1, gas override 3/3/1/1 blinking to 0/0/0/0, standby 1/1/0/0, off 0/0/0/0.
  DISTANCE_CAR (2/1/0) and SETSPEED_SPEED keep their values through the blink.
  """
  override = enabled and ev6.override_frames >= 0
  shown = enabled and (not override or ev6.override_frames % OVERRIDE_BLINK_PERIOD < OVERRIDE_BLINK_ON)
  values_161.update({
    "SETSPEED": 3 if shown else 1 if main_standby else 0,
    "SETSPEED_HUD": (3 if override else 2) if shown else 1 if main_standby else 0,
    "TARGET": 1 if shown else 0,
    "DISTANCE_SPACING": 1 if shown else 0,
    "TARGET_DISTANCE": ev6.desired_distance if enabled else NO_DISTANCE,
  })
  values_162["LEAD_DISTANCE"] = float(np.clip(ev6.lead_distance, 0.0, 204.5)) if ev6.lead_distance is not None else NO_DISTANCE
  if ev6.sign_speed is not None:
    values_162.update({"SPEEDLIMIT": ev6.sign_speed, "SPEEDLIMIT_FLASH": ev6.sign_flash, "SIGNS": ev6.sign_extra})


def create_radar_heartbeat(counter, brake_pressed, accelerator_pressed):
  d = bytearray.fromhex("000000000000000000000000ff1fffff55ffff00a8000000")
  d[2] = counter & 0xff
  d[4] = (d[4] & ~1) | int(brake_pressed)
  d[22] = (d[22] & ~1) | int(accelerator_pressed)
  crc = hkg_can_fd_checksum(0x100, None, d)
  d[0], d[1] = crc & 0xff, crc >> 8
  return CanData(0x100, bytes(d), 0)


def create_ev6_acan_messages(frame: int, yaw_rate_dps: float, steering_angle_deg: float, speed_ms: float,
                             cruise_engaged: bool) -> list[CanData]:
  """EV6 HDA II ACAN frames the silenced ADAS ECU sends to the front radar.

  0x100 (100 Hz) carries filtered vehicle motion, unlike the PE's static heartbeat:
  bytes 4-5 yaw rate 0.01 deg/s, 6-7 steering angle 0.1 deg, 8-9 speed 0.01 m/s (all signed LE),
  12-13 0x1FFF (invalid), 14-15 a yaw-proportional term (~2.94 per deg/s), 16-18 55 ff ff,
  20 0xA0 while cruise is engaged without gas override. 0x500 (5 Hz) byte 3 is speed in m/s.
  """
  def s16(value: float) -> bytes:
    return int(np.clip(round(value), -32768, 32767)).to_bytes(2, "little", signed=True)

  d = bytearray(24)
  d[2] = frame & 0xFF
  d[4:6] = s16(yaw_rate_dps * 100)
  d[6:8] = s16(steering_angle_deg * 10)
  d[8:10] = s16(speed_ms * 100)
  d[12:14] = (0x1FFF).to_bytes(2, "little")
  d[14:16] = s16(yaw_rate_dps * 2.94)
  d[16:19] = b"\x55\xff\xff"
  d[20] = 0xA0 if cruise_engaged else 0x00
  d[0:2] = hkg_can_fd_checksum(0x100, None, d).to_bytes(2, "little")
  ret = [CanData(0x100, bytes(d), 0)]
  if frame % 20 == 0:
    e = bytearray(16)
    e[2] = (frame // 20) & 0xFF
    e[3] = int(np.clip(speed_ms, 0, 255))
    e[0:2] = hkg_can_fd_checksum(0x500, None, e).to_bytes(2, "little")
    ret.append(CanData(0x500, bytes(e), 0))
  return ret
