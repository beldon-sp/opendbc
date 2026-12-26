from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase, GearShifter
from opendbc.car.byd.radar_gap import (GAP_Y_FRESH_S, GAP_Y_PAIR_GATE_M,
                                       PRESENCE_VISIBLE, RadarGapMonitor)
from opendbc.car.byd.radar_multitarget import (SLOT_Y_ADDRS, Y_BAND_MAX_M, Y_BAND_MIN_M,
                                               Y_C0, Y_CODE_ZERO, Y_K)
from opendbc.car.byd.values import DBC, CarControllerParams

# Boot-mid-cruise engage hold (see the latch block in update): when the device
# boots while the stock ACC is already engaged, cruiseState.enabled is held
# False for this long after CAN start, then let through - so the engagement
# edge happens exactly once, late, when every NO_ENTRY gate is ready. Matches
# the selfdrived ready window (~15 s) and the vendor's own boot-mid-cruise
# drive (route 7--12e: radar ACC active from t=0, their latch held 0 through
# t=17.5 s, then one edge - OP enabled the same frame).
BOOT_LATCH_HOLD_TIME = 15.0  # seconds

# ACC-main fall debounce: the camera itself drops the ACC main posture for
# ~2 s with no button event (route 11 t=156.4, route 12 t=200.3: AccState and
# AccOn1 fall together, then recover). Since main-on is the arm for BOTH axes,
# a raw fall flaps every state machine OP has. Hold main through drops shorter
# than this. This 0.5 s availability latch and the carcontroller TX-gate mirror
# (ACC_MAIN_FALL_MIRROR_S, same value) fall together. The panda holds its own
# copy much LONGER in wall-clock: BYD_ACC_MAIN_FALL_HOLD counts 60 frames of
# 0x32D, measured 50.0 Hz on the Song Plus (12-26 rlog sweep) = 1.2 s, and 0.5 s
# is below 60 frames for any rate under 120 Hz - so OP always stops transmitting
# first regardless. An OP/panda window mismatch in the other direction would
# punch holes into the 0x316/0x32E streams.
AVAIL_FALL_DEBOUNCE_TIME = 0.5  # seconds of card loop (100 Hz)


class StuckPreparedWatchdog:
  """Stuck-prepared refusal detector (see CarControllerParams.STEER_STUCK_PREP_FRAMES).

  Counts NEW EPS 0x318 frames whose signature is Prepared=1 + CruiseActivated=0
  + |MainTorque|<20 with no brake press. Fires steerFaultTemporary after
  STEER_STUCK_PREP_FRAMES consecutive such frames; any signature break resets
  it. Brake refusals (route 4: 16 s of c=0/mt=0 under braking) and normal
  engage waits (Prepared=0, route 36) never accumulate.

  New-frame detection: some platforms ship this EPS with a CONSTANT 4-bit
  Counter (route 1e seg14 2026-12-13: byte6 nibble pinned at 15 for the whole
  drive, 991 signature frames never advanced the count -> the watchdog never
  fired and the driver got 48.8 s of silent refusal). Detect a non-rolling
  counter and fall back to counting update() calls at the card loop rate,
  doubling the threshold to keep the same wall-clock time. On a rolling
  platform a frozen counter (stale message after a CAN dropout) stops
  accumulating instead.
  """

  # update() calls with an unchanged counter before declaring the counter
  # non-rolling / the message stale (~0.5 s at the 100 Hz card loop; normal
  # 50 Hz frame duplication never exceeds a few consecutive calls)
  STUCK_COUNTER_CALLS = 50

  # signature-break tolerance: the refusal stream is NOT perfectly clean -
  # route 1e seg14 (2026-12-13 15:22) shows the EPS interleaving a 2-frame
  # b0=8/b0=10 self-report flicker every ~1.5 s inside an otherwise solid
  # prep=1/act=0/mt=0 refusal (17 s window, 769 clean frames, longest run
  # 1.5 s). A strict consecutive count maxed out at 74 and never reached the
  # threshold, so the driver got zero alerts for 48.8 s. Tolerate breaks up
  # to this many frames (0.2 s); a REAL break (recovered session = act=1
  # sustained, sustained prep=0 engage wait, braking) exceeds it and resets.
  SIGNATURE_BREAK_TOLERANCE_FRAMES = 10

  # C4 err2-lead fast path: EPS frames of confirmed kicked-session signature
  # before firing steerFaultTemporary early (0.1 s at 50 Hz) instead of the
  # full STEER_STUCK_PREP_FRAMES 2 s wait
  ERR2_LEAD_FRAMES = 5

  # C4 curve bypass: EPS frames of refusal signature in a real curve before
  # firing early (0.6 s at 50 Hz) - shorter than the err2 path's window
  # because the curve verdict alone (no EPS fault-bit lead) is a weaker
  # confirmation, but still 3x sooner than the default 2 s. Gated behind
  # seen_active: the stuck signature (prep=1 + act=0 + mt=0) is IDENTICAL to
  # a first-engage handshake — the LKAS_Prepared bit echoes our own burst and
  # act only rises after acceptance — so without the gate, a curve-entry
  # engage whose EPS takes >0.6 s to activate would fire a false audible
  # alert. The err2 path needs no gate: err=2 is an EPS fault bit that a
  # clean handshake never sets.
  CURVE_BYPASS_FRAMES = 30

  # Highway refusal fast path (2026-12-20 route17 rlog: dead sessions at
  # 90-116 km/h ran 8-11 s of SOLID prep=1+act=0+mt=0+err=0+warn=0 while
  # latActive stayed up — at 110 km/h a dead rack drifts 61 m per 2 s and the
  # 12-13 build had no alert at all). Past STEER_HIGHWAY_REFUSAL_V the refusal
  # signature fires at STEER_HIGHWAY_BYPASS_FRAMES (0.6 s, same geometry as
  # the curve bypass) instead of the nominal 2 s. Same seen_active gate: a
  # highway first engage whose EPS is slow to accept looks identical to a
  # refusal and must not false-fire an audible alert.
  HIGHWAY_BYPASS_FRAMES = 30

  def __init__(self, frames: int):
    self.frames = frames
    self.count = 0
    self.break_count = 0
    self.last_counter = None
    self.ever_rolled = False
    self.same_calls = 0
    # set once the EPS declared an executing session (act=1) since process
    # start; gates the curve bypass (see comment above). Like every other
    # field, reset with the instance (new process = new ignition).
    self.seen_active = False

  def update(self, prepared: bool, cruise_activated: bool, main_torque: float,
             brake_pressed: bool, counter: int, err2_lead: bool = False,
             curve: bool = False, highway: bool = False) -> bool:
    if self.last_counter is None:
      new_frame = True
    elif counter != self.last_counter:
      new_frame = True
      self.ever_rolled = True
      self.same_calls = 0
    else:
      self.same_calls += 1
      # constant-counter platform: every call is a sample; rolling platform
      # with a frozen counter (stale CAN frame): stop accumulating
      new_frame = not self.ever_rolled
    self.last_counter = counter
    if cruise_activated:
      # the EPS declared an executing session at least once: later stuck
      # signatures are refusals of a LIVE session, not engage handshakes
      self.seen_active = True
    stuck = bool(prepared) and not bool(cruise_activated) and abs(int(main_torque)) < 20 and not bool(brake_pressed)
    if new_frame:
      if stuck:
        self.count += 1
        self.break_count = 0
        # C4 fast path (docs/refusal-storm-fix-2026-12-14.md): the mid-storm
        # onset signature is SteerErrorCode=2 LED the act 1->0 drop (the C1
        # hold window proves the lead). That is the EPS actively kicking a
        # live session - not an engage wait - so don't ride out the full 2 s
        # nominal-active zero-torque window: after ERR2_LEAD_FRAMES (0.1 s)
        # of the confirmed signature, jump the count so this update fires.
        # steerFaultTemporary is non-latching (controlsd.py:133 -> latActive=0
        # + steerTempUnavailable alert); the C3 gap geometry retries under it,
        # and the alert self-clears on re-activation. Unlike the curve path,
        # no seen_active gate: err=2 is an EPS fault bit, never raised by a
        # clean handshake, so a boot-engage refusal is still a real refusal.
        # C4 curve bypass: after CURVE_BYPASS_FRAMES (0.6 s) of the refusal
        # signature IN A REAL CURVE, fire early - lateral control matters
        # most there. Gated on seen_active: without it, a curve-entry first
        # engage with a slow EPS would false-fire (same signature, no fault
        # bit behind it).
        if (err2_lead and self.count >= self.ERR2_LEAD_FRAMES) or \
           (curve and self.seen_active and self.count >= self.CURVE_BYPASS_FRAMES) or \
           (highway and self.seen_active and self.count >= self.HIGHWAY_BYPASS_FRAMES):
          self.count = self.frames * 2  # >= both the rolling and 2x thresholds
      else:
        self.break_count += 1
        if self.break_count > self.SIGNATURE_BREAK_TOLERANCE_FRAMES:
          self.count = 0
    frames = self.frames * (2 if not self.ever_rolled else 1)
    return self.count >= frames


class CruiseSetpointClassifier:
  """Classifies ACC setpoint changes: user stalk button vs car-side rewrite.

  The 宋 PLUS cluster's TSR / speed-limit assist ("限速联动") rewrites
  ACC_HUD_ADAS.SetSpeed whenever it reads a new limit sign (2026-12-13 all-day
  logs: ~134 such rewrites). openpilotLongitudinalControl then chases every
  jump at full accel / full regen - the "没踩油门突然加速几次又停下" complaint.
  The planner now ramps toward car-side changes gently, but user stalk presses
  (RES / SET / CANCEL) must keep their instant response, so the two origins
  must be told apart.

  Classification: a setpoint change within USER_WINDOW of a RES/CANCEL button
  press is user-side; anything else is car-side. The verdict is held (sticky)
  until the next change so the 20 Hz planner can never miss the label of a
  change it sees between two 100 Hz carState frames.
  """

  USER_WINDOW_FRAMES = 150  # 1.5 s at the 100 Hz card loop

  def __init__(self):
    self.prev_speed = None
    self.btn_window = 0
    self.car_side = False

  def update(self, speed: float, res_btn_rising: bool, cancel_btn_rising: bool) -> bool:
    if res_btn_rising or cancel_btn_rising:
      self.btn_window = self.USER_WINDOW_FRAMES
    else:
      self.btn_window = max(0, self.btn_window - 1)
    if self.prev_speed is not None and abs(speed - self.prev_speed) > 1e-3:
      self.car_side = self.btn_window == 0
    self.prev_speed = speed
    return self.car_side


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["DRIVE_STATE"]["Gear"]

    self.lkas_prepared = False
    # EPS's own warning flag (0x318 SteerWarning). Observed in the two
    # post-v2 "LKAS Fault" latches (routes 28/2b 2026-10): 0.4-0.7 s BEFORE
    # err=4+TorqueFailed the EPS drops MainTorque to 0 and raises Warn while
    # keeping CruiseActivated=1 - a torque abort we could not see in
    # SteerErrorCode alone (it stayed 0 through the whole abort). The
    # controller stands down on it (root cause 18).
    self.steer_warning = False
    # EPS session-phase bit ("executing now") - read by the controller's c0
    # guard (root cause 17 B): Active=1 that never gets accepted is a dead
    # stream, not a session to keep storming at
    self.cruise_activated = False
    # Blip-debounced view of cruise_activated (see values.STEER_ACT_BLIP_FRAMES
    # and carcontroller guard B): the refusing EPS pulses act=1 for 2 frames
    # every ~1 s; the refusal state machine must see those as noise. Raw
    # cruise_activated stays for onset attribution, yield logic and guard C.
    self.cruise_activated_real = False
    self._act_run_frames = 0
    self.torque_failed = False
    self.stuck_watchdog = StuckPreparedWatchdog(CarControllerParams.STEER_STUCK_PREP_FRAMES)
    self.setpoint_classifier = CruiseSetpointClassifier()
    self.steer_error = 0
    # C1 refusal attribution (docs/refusal-storm-fix-2026-12-14.md): err=2
    # hold window (card-loop ticks) + previous CruiseActivated for onset edges
    self.err2_hold_ticks = 0
    self.prev_cruise_activated = False
    self.res_btn_pressed = False
    self.counter_pcm_buttons = 0
    # Stalk-blinker side mapping override (see update): 1 = exchange the
    # (2,3) left / (4,5) right detent sets - only for a stalk that reads the
    # opposite way; the 宋 was confirmed correct with the default
    # (2026-10-05..07 road test, sunnypilot). Read once at init - restart to
    # pick up changes.
    self.blinker_stalk_swap = False
    try:
      with open('/data/params/BydBlinkerStalkSwap') as f:
        self.blinker_stalk_swap = int(f.read().strip()) != 0
    except Exception:
      try:
        from openpilot.common.params import Params
        val = Params().get('BydBlinkerStalkSwap', block=False)
        self.blinker_stalk_swap = val is not None and int(val) != 0
      except Exception:
        pass
    self.eps_state_msg = {}
    self.is_cruise_latch = False
    self.boot_frames = 0  # update() calls since process start (100 Hz card loop)
    self.avail_fall_frames = 0  # consecutive updates without the ACC main posture
    # one genuine radar session (AccControlActive / AccState 2/3/5) seen this
    # drive cycle - same lifecycle as boot_frames (process start == ignition).
    # Gates the engage latch: the ignition-leftover posture (AccState=1,
    # SetSpeed=30, AccOn1=1, still in Park - route 0000000f) reports main
    # without a session and must never arm OP by itself.
    self.ever_engaged = False
    # cancel (BTN_AccCancel) is the user's exit: rising edge clears the arm
    # AND suppresses the standby/session auto-re-arm until a fresh SET edge
    # or an ACC main off->on cycle (user matrix 2026-12-13: 关闭 set = 退出控车).
    self.cancel_btn_prev = False
    self.cancel_btn_pressed = False
    self.cancel_suppressed = False
    # reverse is an exit too (2026-12-20 drive: R->D left the latch armed through
    # the reverse window -> cruiseMismatch, and the ACC domain latched
    # AccState=7 / Notify=ACC_ERROR minutes after). Clearing the arm on the
    # not-R -> R edge reuses the CANCEL exit path: same suppression, so a fresh
    # SET/RES edge or a main off->on cycle is required to re-arm after D again.
    self.was_reverse = False
    # stock camera's ACC_MPC_STATE (bus 2); echoed back on bus 0 by the
    # controller so the spoofed LKAS request keeps the camera's SETME_* fields
    self.cam_lkas = {}
    # ACC domain frames (bus 2) as the OP-longitudinal echo base
    self.radar_acc_msg = {}
    self.adas_msg = {}
    self.aeb_msg = {}

    # BYD T8 forward-gap monitor (docs/byd-radar-010x.md §④e/§④f): its OWN
    # CANParser for bus1 0x109/0x10A, driven by CarInterface.update. Kept
    # outside get_can_parsers on purpose - the base aggregates canValid/
    # canTimeout over those dicts, and bus1 availability must not start
    # emitting CAN FAULTED on trims whose MRR stays silent. Telemetry only
    # until the BydRadarGapGate param flips (road-test gate, desire_helper_byd).
    self.gap_cp = None
    if Bus.radar in DBC[CP.carFingerprint]:
      # stage-3 y supply (byd-radar-y-wire-port 3.2): the C-F0 rows ride this
      # same independent parser (canValid/canTimeout semantics untouched).
      gap_msgs = [(265, 25), (266, 25)] + [(a, 15) for a in SLOT_Y_ADDRS]
      self.gap_cp = CANParser(DBC[CP.carFingerprint][Bus.radar], gap_msgs, 1)
    self.gap_mon = RadarGapMonitor()
    # D3 y pairing state: per-row (d, y) latched at its own F0 frame, plus
    # pairing counters for the gap telemetry surface (3.5, no new capnp)
    self._gap_y_rows: dict[int, tuple[float, float]] = {}
    self._gap_y_steps: dict[int, int] = {}
    self._gap_step = 0
    self.gap_y_pair = (0, 0)  # (paired, seen) steps

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_adas = can_parsers[Bus.adas]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # EPS feedback (also read back by the ADAS domain)
    self.lkas_prepared = bool(cp.vl["ACC_EPS_STATE"]["LKAS_Prepared"])
    self.cruise_activated = bool(cp.vl["ACC_EPS_STATE"]["CruiseActivated"])
    # Blip debounce: only a sustained act run counts as a real session for the
    # refusal state machine. A 2-frame echo pulse never reaches the threshold.
    if self.cruise_activated:
      self._act_run_frames += 1
    else:
      self._act_run_frames = 0
    self.cruise_activated_real = self._act_run_frames > CarControllerParams.STEER_ACT_BLIP_FRAMES
    self.torque_failed = bool(cp.vl["ACC_EPS_STATE"]["TorqueFailed"])
    self.steer_warning = bool(cp.vl["ACC_EPS_STATE"]["SteerWarning"])
    # EPS's own warning level: observed 0 while idle and in clean sessions,
    # 2 as a ~0.5 s stand-down warning before it escalates to 4 + SteerWarning
    # + TorqueFailed (route c9f1698c82 seg 0). The controller obeys it like
    # the vendor obeys the EPS state bits.
    self.steer_error = int(cp.vl["ACC_EPS_STATE"]["SteerErrorCode"])
    self.eps_state_msg = cp.vl["ACC_EPS_STATE"]

    # Refusal attribution (docs/refusal-storm-fix-2026-12-14.md C1): mid-storm
    # session drops are led by SteerErrorCode=2, but the err bit only lives
    # ~0.1 s (1-2 frames at 50 Hz) - a same-frame read misses it (12-13 rlogs:
    # 89 err=2 frames, 100% within 0.6 s BEFORE the act 1->0 drop, only 2
    # co-incident). Hold err=2 for 0.5 s of card-loop frames so the onset
    # classifier sees the EPS-kicked signature; the act 1->0 logging itself
    # happens at the end of update() (needs brakePressed).
    if self.steer_error == 2:
      self.err2_hold_ticks = int(0.5 * 100)
    elif self.err2_hold_ticks > 0:
      self.err2_hold_ticks -= 1

    # stock camera's ACC_MPC_STATE (bus 2); the controller echoes this frame
    # onto bus 0 with the LKAS torque overridden. Echoing the camera's SETME_*
    # / MPC_State fields is required - building the frame from scratch faults
    # the DiPilot ADAS domain ('check multifunction video controller').
    self.cam_lkas = cp_adas.vl["ACC_MPC_STATE"]

    # ACC domain frames (bus 2) cached as the echo base for OP longitudinal
    # (transparent ACC_CMD/ACC_HUD/ACC_AEB replacement onto bus 0). Empty dicts
    # before the first frame - the controller synthesizes an idle ACC_CMD then.
    self.radar_acc_msg = dict(cp_adas.vl["ACC_CMD"])
    self.adas_msg = dict(cp_adas.vl["ACC_HUD_ADAS"])
    self.aeb_msg = dict(cp_adas.vl["ACC_AEB"])

    # speed
    # Song Plus DM-i: the 0x122 wheel-speed message reads all zeros and the
    # 0x418 BSD_RADAR VEHICLE_SPEED field is constant (~8.5), so neither is a
    # usable speed. The real vehicle speed comes from 0x1f0 ESP_SPEED
    # (20 Hz, bus 0) byte 4 - note the signal is 0.9 km/h per bit, NOT 1.0
    # (GPS fit on the 2026-10-02/03 road tests: true = 1.113 x raw, flat over
    # 20-120 km/h; the earlier "verified against camera odometry" claim was
    # circular - the odometry scale was itself anchored to this signal).
    # CarStateBase folds that in via CP.wheelSpeedFactor = HUD_MULTIPLIER.
    vehicle_speed_kph = cp.vl["ESP_SPEED"]["VehicleSpeed"]
    ret.vEgoRaw = vehicle_speed_kph * CV.KPH_TO_MS * self.CP.wheelSpeedFactor
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    # The BYD cluster over-reads the calibrated (GPS-anchored, 10/9) speed by
    # ~9% (drive route 4: cluster 38/48 vs device 35/44 km/h, both episodes).
    # Put the UI number on the cluster's scale so driver and screen agree;
    # control stays anchored to calibrated truth (this field is display-only).
    ret.vEgoCluster = ret.vEgo * CarControllerParams.CLUSTER_OVERREAD
    ret.standstill = ret.vEgoRaw < 0.05

    ret.brakeHoldActive = False

    # gear
    can_gear = int(cp.vl["DRIVE_STATE"]["Gear"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    ret.doorOpen = any([cp.vl["BCM"]["RearLeftDoor"],
                        cp.vl["BCM"]["FrontLeftDoor"],
                        cp.vl["BCM"]["RearRightDoor"],
                        cp.vl["BCM"]["FrontRightDoor"]])
    # the car already enforces the seatbelt warning itself; OP does not need to
    # block engagement on it. The DriverSeatBeltFasten bit encoding is also
    # unverified on Song Plus DM-i (would otherwise report unlatched while
    # buckled). Matches the community BYD_Files port.
    ret.seatbeltUnlatched = False

    # pedals - the analog 0.01/unit signals idle at LSB noise, and >0.01 means
    # a single count of noise fires the press. The 2026-10 road tests show the
    # cost: openpilot state flapped enabled<->overriding 8x in 2 s (route 2d
    # t=1485, 31 t=1486) - each false gas fire releases the longitudinal
    # actuator for seconds while the stock radar FORCE_ACCEL-bounces (st 5,
    # AccControlActive 0) - the "车控退出几秒才回来" the driver feels.
    # 0.05 (5 counts) clears the noise band and still trips on a real touch.
    ret.gasPressed = cp.vl["PEDAL"]["AcceleratorPedal"] > CarControllerParams.PEDAL_PRESS_THRESHOLD
    # raw brake is a deprecated-group member in this fork's CarState (no consumer);
    # the analog pedal press feeds brakePressed below (0.05 = 5 counts, see PEDAL_PRESS_THRESHOLD)
    ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BrakePressed"]) or \
      cp.vl["PEDAL"]["BrakePedal"] > CarControllerParams.PEDAL_PRESS_THRESHOLD

    # steering
    ret.steeringAngleDeg = cp.vl["EPS"]["SteeringAngle"]
    # EPS-reported wheel rate in deg/s (4 deg/s/bit, 0-1020); used by the LKAS
    # envelope gate to tell a settled wheel from a full-lock-speed swing
    ret.steeringRateDeg = cp.vl["EPS"]["SteeringAngleRate"]
    # bus0 0x222 YAW_RATE (dbc from carrot2 byd_han_dmev_2020.dbc, validated
    # against kinematic yaw on our car: corr 0.90-0.97, slope ~1.0, left
    # positive - docs/byd-carrot2-reference-2026-10-21.md s7.6). Guard: fields
    # decoded from an all-zero raw payload are the ECU-not-ready pattern -
    # (0*0.002133-2.094)-(0*0.002133-0.13) = -1.964 rad/s of pure offset-factor
    # garbage, never a real sample (straight driving idles at raw ~981/61,
    # i.e. mid-scale). Before the very first frame the parser leaves vl at its
    # 0.0 init (no factor applied) and both branches below yield 0.0 anyway.
    yaw_rate = cp.vl["YAW_RATE"]["YawRate"]
    yaw_offset = cp.vl["YAW_RATE"]["YawRateOffset"]
    if abs(yaw_rate + 2.094) < 1e-9 and abs(yaw_offset + 0.13) < 1e-9:
      ret.yawRate = 0.0
    else:
      ret.yawRate = yaw_rate - yaw_offset
    ret.steeringTorque = cp.vl["ACC_EPS_STATE"]["SteerDriverTorque"]
    ret.steeringTorqueEps = cp.vl["ACC_EPS_STATE"]["MainTorque"]
    # 5-frame debounce: single-frame torque noise spikes must not flap
    # steeringPressed (they would keep selfdrived in overriding)
    ret.steeringPressed = self.update_steering_pressed(
      bool(abs(ret.steeringTorque) > CarControllerParams.STEER_THRESHOLD), 5)

    # stock ACC status; LKA is coupled to the stock ACC on this platform
    # Song Plus DM-i encodes AccState differently from Han: 1 = main on /
    # standby (also the ignition-leftover state, SetSpeed=30, AccOn1=1, still
    # in Park - route 0000000f), 2/3/5 = engaged-only states. Two independent
    # things live in here:
    #
    #   main    = AccOn1 or AccState in (1,2,3,5)  - the stalk's main switch.
    #             Survives brake-cancel / CANCEL / the radar's bounce blips
    #             (AccOn1 stays 1 through all of them, route 11/12); drops
    #             only when the driver turns ACC off (or the camera glitches,
    #             hence the debounce).
    #   session = AccControlActive or AccState in (2, 3, 5) - the radar
    #             actually commanding (0x32e). Bounces (60-110 ms AccState
    #             2<->1 flaps), drops on brake (stock auto-resumes ~40 ms
    #             after release, route 11/12: 5/5 windows) and on CANCEL.
    #
    # cruiseState.available = debounced main - it must track the stalk, not
    # the radar's session churn.
    acc_state = int(cp_adas.vl["ACC_HUD_ADAS"]["AccState"])
    acc_on1 = bool(cp_adas.vl["ACC_HUD_ADAS"]["AccOn1"])
    raw_main = acc_on1 or acc_state in (1, 2, 3, 5)
    self.avail_fall_frames = 0 if raw_main else self.avail_fall_frames + 1
    acc_main = raw_main or self.avail_fall_frames < int(AVAIL_FALL_DEBOUNCE_TIME * 100)
    ret.cruiseState.available = acc_main
    set_speed = cp_adas.vl["ACC_HUD_ADAS"]["SetSpeed"]
    # follow the stock ACC set speed directly (community port does the same);
    # no artificial 30 km/h floor.
    # UNITS (2026-12-12 drive logs): SetSpeed is the CLUSTER scale (the number
    # on the stalk HUD). cruiseState.speed must be the openpilot contract -
    # same scale as vEgo (calibrated truth) - or the longitudinal planner
    # chases a target ~8.6% above truth while carcontroller's minimal-brake
    # clamp releases at cluster scale, and the two fight: OP's AccelCmd sits
    # at 0.00 for tens of seconds (the "SET 后不控车" complaint) and chatters
    # to sudden catch-up accel right at the boundary (the 忽加忽刹 sawtooth,
    # aEgo ±1 m/s² period ~3 s). speedCluster keeps the display number.
    ret.cruiseState.speedCluster = set_speed * CV.KPH_TO_MS if acc_main else 0.
    ret.cruiseState.speed = ret.cruiseState.speedCluster / CarControllerParams.CLUSTER_OVERREAD

    acc_control_active = bool(cp_adas.vl["ACC_CMD"]["AccControlActive"])
    standstill_state = bool(cp_adas.vl["ACC_CMD"]["StandstillState"])
    ret.cruiseState.standstill = standstill_state
    ret.cruiseState.nonAdaptive = False

    self.res_btn_prev = self.res_btn_pressed
    self.res_btn_pressed = cp.vl["PCM_BUTTONS"]["BTN_AccUpDown_Cmd"] != 0
    self.cancel_btn_prev = self.cancel_btn_pressed
    self.cancel_btn_pressed = bool(cp.vl["PCM_BUTTONS"]["BTN_AccCancel"])
    self.counter_pcm_buttons = cp.vl["PCM_BUTTONS"]["Counter"]

    # setpoint origin classification for the planner's gentle car-side ramp
    # (custom.CarStateSP.cruiseSpeedChangedCarSide): user RES/CANCEL presses
    # keep the instant chase; cluster TSR rewrites get ramped
    ret_sp.cruiseSpeedChangedCarSide = self.setpoint_classifier.update(
      ret.cruiseState.speed,
      self.res_btn_pressed and not self.res_btn_prev,
      self.cancel_btn_pressed and not self.cancel_btn_prev)

    stock_acc_on = acc_control_active or acc_state in (2, 3, 5)
    # vendor parity (op_byd decompile 2026-10-05): the arm is re-judged EVERY
    # main-on cycle - main off clears ever_engaged, so an ACC off/on round
    # trip must show a fresh genuine session before OP arms again. Our old
    # process-monotonic flag let a stale session arm a later pure-set cycle.
    #
    # 2026-12-13 drive (route 0000000e seg0): the stalk SET press is itself the
    # activation intent - the MPC answered repeated SETs with ACC_ERROR for
    # 11 s straight (Notify=ACC_ERROR, six presses, 33->23 km/h) before the
    # session stuck at 23 km/h. Gating the arm on a live session left OP
    # lateral dead the whole time ("SET 后没立即横向控车"). A SET/RES edge on
    # an armed main now latches the arm directly. Safe: the longitudinal output
    # stays gated on the live session downstream (carcontroller session gate +
    # panda acc checks); only lateral goes live on the press.
    #
    # 2026-12-13 route 00000010 matrix (user spec): SET arms lateral alone;
    # a live session adds longitudinal; session drops (brake / CANCEL of the
    # session / the radar's bounces) keep lateral; the stalk CANCEL press is
    # the exit for both axes. The cancel edge therefore clears the arm AND
    # suppresses the stock-session auto-re-arm: the radar needs a beat to drop
    # its session after CANCEL, and without the suppression the very next
    # frame's `or stock_acc_on` would eat the exit and re-engage OP. The
    # suppression lifts on a fresh SET/RES edge or a main off->on cycle
    # ("开 acc 就能控横向" - the observation the user wants to keep).
    # Reverse gear takes the identical exit: shifting to R is a deliberate
    # hand-back; holding the arm through the reverse window only produces a
    # cruiseMismatch (SD disabled, PCM enabled) and leaves the session armed
    # for a stale resume the moment D is selected again (2026-12-20 drive).
    is_reverse = ret.gearShifter == GearShifter.reverse
    reverse_edge = is_reverse and not self.was_reverse
    self.was_reverse = is_reverse
    if reverse_edge or (self.cancel_btn_pressed and not self.cancel_btn_prev):
      self.ever_engaged = False
      self.cancel_suppressed = True
    if acc_main:
      if self.res_btn_pressed and not self.res_btn_prev:
        self.ever_engaged = True
        self.cancel_suppressed = False
      if not self.cancel_suppressed:
        self.ever_engaged = self.ever_engaged or stock_acc_on
    else:
      self.ever_engaged = False
      self.cancel_suppressed = False

    # cruiseState.enabled = the arm latch: main-on (debounced) + ever engaged.
    # Brake and session drops deliberately do NOT clear it - that is the whole
    # point: the longitudinal state machine stops churning with the radar's
    # session (brake -> stock standby -> old latch fell -> pcmDisable killed
    # both axes; CANCEL/bounce did the same with no auto-recovery), lateral
    # survives everything short of main-off, and the longitudinal output is
    # gated on the live session downstream (carcontroller session gate +
    # panda acc checks). AccControlActive is the reliable session signal: 0
    # at ignition-leftover/standby, 1 whenever the MPC actually commands ACC,
    # including the SNG standstill hold (StandstillState=1). The stalk CANCEL
    # press is the one user exit (2026-12-13 matrix: 关闭 set = 退出控车).
    self.is_cruise_latch = acc_main and self.ever_engaged

    # boot-mid-cruise engage hold: reporting the raw latch immediately after
    # boot fires the pcmEnable edge while OP cannot act on it (canValid still
    # false / NO_ENTRY ready window), eating it for good - OP stays disabled
    # until the driver cycles ACC (route 0000000f: 20.6 s ACC-on/OP-off).
    # Holding the latch low here makes the edge land late and genuine instead:
    # OP engages the frame the hold expires. A SET pressed during the hold is
    # absorbed into the hold-end edge. cruiseState.available stays live.
    self.boot_frames += 1
    if self.boot_frames < int(BOOT_LATCH_HOLD_TIME * 100):  # card loop = 100 Hz
      self.is_cruise_latch = False

    ret.cruiseState.enabled = self.is_cruise_latch
    # stock LKA is coupled to the stock ACC on this platform; used by the
    # experimental angle path for engagement gating
    self.lka_on = ret.cruiseState.enabled

    # stalks and blind spots
    # Song Plus: the Han-layout LeftIndicator/RightIndicator bits (STALKS
    # byte0) NEVER move on this car - drive route 4 (2026-10-04): byte0
    # constant 0x01 through two 5-7 s stalk holds. The stalk position lives in
    # TURN_SIGNAL_SWITCH (byte4, 36|3@1+) and the vendor decodes it as two
    # SETS, not two singles - carstate.py.disasm 10706/10756:
    #   leftBlinker = switch in (2, 3), rightBlinker = switch in (4, 5)
    # (BYD_SONG_PLUS is in its ALT_BLINKER_CARS list: stalk-based blinkers).
    # Confirmed on the car (sunnypilot road test, 415-segment raw sweep):
    # a flick reads 1 -> transient -> held detent, right = 4 then 5,
    # left = 2 then 3. The earlier single-value guess (5 = left) inverted both
    # sides and is what the road test hit: every "right lane change" fired off
    # the 0.2-0.3 s transient 4 (60 starting-right events, all on blips; zero
    # long right holds in 415 segments), while a real left hold (3) decoded as
    # no blinker at all - "right works, left does nothing".
    switch = int(cp.vl["STALKS"]["TURN_SIGNAL_SWITCH"])
    left_vals, right_vals = ((4, 5), (2, 3)) if self.blinker_stalk_swap else ((2, 3), (4, 5))
    ret.leftBlinker = switch in left_vals
    ret.rightBlinker = switch in right_vals
    ret.espDisabled = False
    ret.stockAeb = bool(cp_adas.vl["ACC_HUD_ADAS"]["AEB"])
    ret.stockFcw = bool(cp_adas.vl["ACC_HUD_ADAS"]["FCW"])

    ret.leftBlindspot = bool(cp.vl["BSD_RADAR"]["LEFT_APPROACH"])
    ret.rightBlindspot = bool(cp.vl["BSD_RADAR"]["RIGHT_APPROACH"])

    # The EPS latches TorqueFailed and gives up all steering input until it is
    # power-cycled (real vehicle, route 0000001c/20/22; the independent
    # yysnet/opendbc port documents the same behavior). Surface it so selfdrived
    # alerts the driver and blocks engagement instead of silently not steering;
    # the controller additionally stands down on the same bit.
    ret.steerFaultPermanent = bool(cp.vl["ACC_EPS_STATE"]["TorqueFailed"])

    # stuck-prepared refusal watchdog (see StuckPreparedWatchdog + values.py
    # STEER_STUCK_PREP_FRAMES): 2 s of Prepared=1 + c=0 + mt=0 (no brake)
    # means the EPS is refusing every retry burst - alert the driver NOW
    # instead of letting the drift run silently to a line crossing.
    # C4 curve bypass input: yaw-rate-derived curvature (1/m). yawRate is the
    # 0x222 body yaw (validated against kinematic yaw, docs/byd-carrot2-
    # reference-2026-10-21.md s7.6); below STEER_CURVE_EXIT_VMIN the ratio is
    # noise-dominated so it never counts as a curve.
    curve = ret.vEgo > CarControllerParams.STEER_CURVE_EXIT_VMIN and \
      abs(ret.yawRate) / ret.vEgo > CarControllerParams.STEER_CURVE_EXIT_K
    # highway bypass input (see StuckPreparedWatchdog.HIGHWAY_BYPASS_FRAMES):
    # the dead-rack drift distance scales with speed, so past ~80 km/h the
    # refusal signature fires 3x sooner (0.6 s) — route17 seg36/40/41
    ret.steerFaultTemporary = self.stuck_watchdog.update(
      self.lkas_prepared, self.cruise_activated,
      int(cp.vl["ACC_EPS_STATE"]["MainTorque"]), ret.brakePressed,
      int(cp.vl["ACC_EPS_STATE"]["Counter"]),
      err2_lead=self.err2_hold_ticks > 0, curve=curve,
      highway=ret.vEgo > CarControllerParams.STEER_HIGHWAY_REFUSAL_V)

    # Refusal onset attribution (C1, see the err2 hold above): a genuine
    # mid-session EPS kick = act 1->0 while the driver still has ACC main on
    # (raw, not the debounced acc_main - a stalk-off release is not a refusal)
    # and the driver is not braking. Log once per edge with the err2-lead
    # classification so post-drive grep separates "EPS kicked us (err=2 led)"
    # from silent refusals (boot-engage class) without new cereal fields.
    if self.prev_cruise_activated and not self.cruise_activated and raw_main and not ret.brakePressed:
      carlog.warning(f"BYD EPS refusal onset: boot={self.boot_frames} err2_lead={self.err2_hold_ticks > 0} " +
                     f"mt={int(cp.vl['ACC_EPS_STATE']['MainTorque'])} drv={int(ret.steeringTorque)} " +
                     f"v={ret.vEgo * 3.6:.0f}")
    self.prev_cruise_activated = self.cruise_activated

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    # Song Plus DM-i bus layout (verified from real vehicle CAN logs):
    #   bus0 = powertrain/chassis + ADAS feedback (EPS, BSD_RADAR, ACC_EPS_STATE, ...)
    #   bus2 = ACC/ADAS command domain (ACC_HUD_ADAS, ACC_CMD)
    dbc = DBC[CP.carFingerprint][Bus.pt]
    pt_messages = [
      ("EPS", 100),              # 0x11f
      ("WHEEL_SPEED", 50),       # 0x122
      ("ESP_SPEED", 20),         # 0x1f0, real vehicle speed in km/h
      ("BCM", 10),               # 0x12d
      ("STALKS", 10),            # 0x133
      ("DRIVE_STATE", 20),       # 0x242
      ("ACC_EPS_STATE", 50),     # 0x318
      ("PEDAL", 20),             # 0x342
      ("PCM_BUTTONS", 10),       # 0x3b0
      ("BSD_RADAR", 10),         # 0x418
      ("YAW_RATE", 50),          # 0x222, real-vehicle rate ~50 Hz (NOT nominal 60)
    ]
    adas_messages = [
      ("ACC_HUD_ADAS", 50),      # 0x32d
      ("ACC_CMD", 50),           # 0x32e
      ("ACC_AEB", 50),           # 0x32f, stock radar AEB heartbeat (echoed on bus 0 by OP long)
      ("ACC_MPC_STATE", 50),     # 0x316, stock camera LKAS frame (echoed on bus 0)
    ]
    return {
      Bus.pt: CANParser(dbc, pt_messages, 0),
      Bus.adas: CANParser(dbc, adas_messages, 2),
    }

  def update_radar_gap(self, can_packets, v_ego: float) -> tuple[bool, bool]:
    """BYD T8 (docs/byd-radar-010x.md): feed the bus1 gap monitor. Called once
    per card step (100 Hz) from CarInterface.update. Returns (closing, new)."""
    if self.gap_cp is None:
      return False, False
    updated = self.gap_cp.update(can_packets)
    fresh = 265 in updated
    # b7 via the factor-1 MSG_109_B7 placeholder: the monitor is u-free and the
    # counts path must never depend on the scale factor (u pinned 0.25 m/count,
    # road-test closed 2026-11-22; docs/byd-radar-010x.md ②/⑧)
    b7 = int(self.gap_cp.vl[265]["MSG_109_B7"])
    presence = int(self.gap_cp.vl[266]["Presence_10A"])
    hud = self.adas_msg
    cls = int(hud.get("HasLead", 0)) * int(hud.get("LeadingDistance", 0))
    y_rel = self._slot_y_rel(updated, b7, presence)
    self.gap_mon.update(0.01, b7, presence, cls, float(v_ego), fresh, y_rel=y_rel)
    return self.gap_mon.closing, self.gap_mon.new_target

  def _slot_y_rel(self, updated, b7: int, presence: int):
    """byd-radar-y-wire-port 3.2: distance-gated slot-row y supply (design D3).

    The C-F0 lateral code is PINNED (2026-11-02, radar_multitarget.py Y_*) and
    rides the gap parser as a factor-1 raw twin. Each row's (d, y) latches at
    its own F0 frame (F0-instant data, y trusted only inside the 8-60 m band).
    At each step the fresh rows pair against the current b7 lead: nearest
    |d_row - b7*0.25| within GAP_Y_PAIR_GATE_M wins; no pair -> None, which is
    exactly the monitor's LANE_UNKNOWN degradation. The lead-validity gate
    mirrors the monitor's b7 source (presence==7 AND 0 < b7 <= 245). Counters
    feed the gap telemetry surface (3.5)."""
    self._gap_step += 1
    seen = self.gap_y_pair[1] + 1
    y_rel = None
    if presence == PRESENCE_VISIBLE and 0 < b7 <= 245:
      b7_m = b7 * 0.25
      best = None
      for addr in SLOT_Y_ADDRS:
        if addr in updated:
          vl = self.gap_cp.vl[addr]
          d = float(vl[f"LongDist_C{addr:X}"])
          code = int(vl[f"MSG_SLOTC_LatCodeRaw_C{addr:X}"]) - Y_CODE_ZERO
          if Y_BAND_MIN_M <= d <= Y_BAND_MAX_M:
            # (base + d_off) = d: the dbc distance already carries the offset
            self._gap_y_rows[addr] = (d, d * Y_K * (code - Y_C0))
            self._gap_y_steps[addr] = self._gap_step
        row = self._gap_y_rows.get(addr)
        step = self._gap_y_steps.get(addr)
        if row is None or self._gap_step - step > round(GAP_Y_FRESH_S / 0.01):
          continue
        dj = abs(row[0] - b7_m)
        if dj <= GAP_Y_PAIR_GATE_M and (best is None or dj < best[0]):
          best = (dj, row[1])
      if best is not None:
        y_rel = best[1]
        self.gap_y_pair = (self.gap_y_pair[0] + 1, seen)
        return y_rel
    self.gap_y_pair = (self.gap_y_pair[0], seen)
    return None
