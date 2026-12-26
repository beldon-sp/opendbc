from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.byd import bydcan
from opendbc.car.byd.values import USE_ANGLE_STEERING, CarControllerParams

LongCtrlState = structs.CarControl.Actuators.LongControlState


def _read_int_param(name: str, default: int = 0) -> int:
  """Init-time param read (d_tmp file first, Params() fallback): these knobs
  are read ONCE at CarController init like BydBlinkerStalkSwap - restart to
  pick up changes. Missing/unparsable = default (feature's own safe value)."""
  try:
    with open(f'/data/params/{name}') as f:
      return int(f.read().strip())
  except Exception:
    try:
      from openpilot.common.params import Params
      v = Params().get(name, block=False)
      return int(v) if v is not None else default
    except Exception:
      return default


# Accel command slew limit (m/s^3), applied at the 50 Hz ACC_CMD rate. The
# vendor's own plan derives JerkUpper/Lower from its jerk and never steps the
# accel; we previously plugged the 100 Hz controller output straight into
# 0x32E, so every plan discontinuity (model lead jitter, session hand-back,
# the SetSpeed zero-blip clamp) landed on the powertrain as a full step - the
# 2026-10-05 driver complaint "一直在加油刹车" (never smooth, alternating
# gas/brake). Asymmetric like the transmitted envelope: rising 1.5, falling
# -1.5 keeps emergency braking reachable (0 -> -4 in ~2.7 s) while cutting
# the command's high-frequency energy.
ACCEL_SLEW_UP = 1.5
ACCEL_SLEW_DOWN = 1.5
# standstill/resume demand cap (see _update_longitudinal)
STARTING_ACCEL_MAX = 0.9
# post-gate soft resume (see _update_longitudinal): 1.5 s comfort floor on
# the decel right after the session gate re-opens, aborted by deeper plan
# demands so emergency authority stays with the slew
RESUME_SOFT_FRAMES = 75     # at the 50 Hz ACC_CMD rate
RESUME_DECEL_MIN = -0.6     # m/s^2 comfort floor during the window
RESUME_SOFT_ABORT = -2.0    # plan demand beyond this exits the window

# panda TX-gate mirror (2026-12-20, the txblk 391-frame bursts). The firmware
# drops safety.controls_allowed via pcm_cruise_check(acc_main_on): acc_main_on
# is the MAIN posture of the stock camera's 0x32D on bus 2 (AccOn1 or AccState
# in {1,2,3,5}) with a 60-frame fall debounce (byd.h BYD_ACC_MAIN_FALL_HOLD,
# whose own comment names this exact hazard: "OP still sending, panda already
# refusing would punch holes into the 0x316/0x32E streams"). When it is down,
# every 0x316 with LKAS_Active=1/nonzero torque and every 0x32E with
# AccControlActive=1 is hard-blocked - and OP stays engaged through the whole
# selfdrived disengage latency, so the route 00000033 EPS-refusal saga recorded
# +177 blocked frames in one burst (3.5 s of missing control commands; the next
# accepted frame lands as a full step - the 加速/刹车过猛 feel). Mirror the same
# posture here with a SHORTER hold. 2026-12-26 measured the Song Plus bus-2
# 0x32D rate at 50.0 Hz (three days of rlogs, 12-12/13/20, median 20 ms, bus-2
# maxgap <=32 ms; the old "measured 100 Hz" note in byd.h is carrot/Han-lineage
# residue) so the panda hold is 1.2 s in practice - but the window is kept
# rate-agnostic: 0.5 s is strictly below 60 frames for any bus rate under
# 120 Hz, so OP stops first whichever claim holds on a future car/ECU rev.
# Declaring standby EARLY is always safe (a standby frame is accepted by the
# firmware regardless of controls_allowed), declaring late is what produces
# the holes. Same 0.5 s as carstate's AVAIL_FALL_DEBOUNCE_TIME: the TX gate
# and the availability latch fall together.
ACC_MAIN_FALL_MIRROR_S = 0.5

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])

    # lateral state (vendor session architecture)
    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.lkas_active = False
    self.retry_burst = 0      # remaining ReqPrepare frames of the engage/retry burst
    self.silence_counter = 0  # armed |request|~0 backstop
    # low-speed fight guards A+B (root cause 17, values.py)
    self.conflict = False     # A: latched while our demand opposes a heavy hand
    self.conflict_frames = 0  # entry debounce (a momentary demand flip must not flap it)
    self.c0_frames = 0        # B: frames of Active=1 with EPS CruiseActivated=0
    self.c0_hold_frames = 0   # B: re-arm hold after a c0 stand-down
    self.c0_prep_frames = 0   # B: frames of the above while the EPS echoes LKAS_Prepared (refused session)
    self.c0_edge_frames = 0   # B: armed at a RAW act 1->0 edge; survives a non-prepared drop (see the arming block in update())
    # C4 event arming (2026-12-20 route 39): previous RAW act frame, for the
    # 1->0 drop edge - see the arming block in update()
    self.prev_raw_c_act = False
    self.echo_frames = 0      # C: request-vs-Echo divergence streak (root cause 18)
    self.echo_ok_frames = 0   # C: symmetric recovery streak - closes a yield saga (see the else branch)
    self.echo_hold_frames = 0  # C: re-arm hold after an echo stand-down
    self.demand_hist = []     # C: recent demand window - echo divergence is judged against it
    # Highway yield-in-place (2026-12-20, docs/highway-yield-in-place-plan-2026-12-20.md):
    # past STEER_HIGHWAY_REFUSAL_V an echo divergence no longer stands the session
    # down (route17: the Active=0 gap itself is what the EPS reads as a cancel at
    # speed) - it yields in place instead: torque ramps to zero, Active=1 keeps
    # streaming, and after STEER_HIGHWAY_YIELD_FRAMES the output soft-starts back
    # (vendor STEER_SOFTSTART_STEP ramp). MAX_CYCLES inside the saga window latch
    # yield_stale (a REAL refusal): the flag only stops further probing and loads
    # the highway echo hold (6 s) - the stand-down's Active=0 gap hands off to
    # carstate's StuckPreparedWatchdog (act 1->0, C4 err2-lead 0.1 s), whose
    # steerFaultTemporary drives the car_events highway tier (solid 0.5 s ->
    # soft-disable). There is NO interface.py mirror of this flag (the plan doc's
    # implementation note moved the handoff onto the watchdog path on purpose);
    # the chain is pinned end-to-end by the real route 0000001b seg18 EPS
    # window in test_byd_alert_chain.py (2.55 s highway self-heal band, ~102
    # km/h; the docs' "route17 seg40" citation did NOT verify - seg40 highway
    # frames never show the act-drop signature, see the fixture script header).
    self.yield_frames = 0        # command frames left in the current yield (>0 = yielding)
    self.yield_cycles = 0        # yields inside the current saga window
    self.yield_window_frames = 0  # frames since the saga window opened
    self.yield_ramp_frames = 0   # soft-start frames left after a yield release
    self.yield_stale = False     # refusal survived MAX_CYCLES yields - honest exit
    # C2 driver-present demand slew clamp (docs/refusal-storm-fix-2026-12-14.md):
    # BYDDriverPresentSlewLimit param = counts/s ceiling while |drv| passes the
    # present threshold (0 = off, gray-roll value 400 = 8 counts/frame). Read
    # once at init like BydBlinkerStalkSwap - restart to pick up changes.
    self.driver_slew_counts = 0
    _slew = _read_int_param('BYDDriverPresentSlewLimit')
    if _slew > 0:
      # 50 Hz command rate; keep >= 1 count so a nonzero param is never a no-op,
      # never looser than the vendor step (16/frame)
      self.driver_slew_counts = max(1, min(16, round(_slew / 50)))

    # C3 refused-retry escalation (docs/refusal-storm-fix-2026-12-14.md,
    # revised design): BYDRefusedGapMs > 0 activates the escalated geometry —
    # first refusal keeps the 1.2 s fast cycle (transient class, vendor
    # re-burst parity), every later refusal in the same saga holds the
    # Active=0 gap BYDRefusedGapMs (gray value 4000 = the measured 3.5-4.2 s
    # EPS self-heal band) so the next ReqPrepare burst lands on a healed EPS
    # instead of inside the refusal window (old behavior: 1.2 s retry into
    # the wound -> 8-21 s storms, 4-22 failed rounds). 0 = off (default,
    # present fast-cycle behavior) until the replay/road A/B. Read once at
    # init like BYDDriverPresentSlewLimit - restart to pick up changes.
    self.refused_gap_counts = 0
    _gap_ms = _read_int_param('BYDRefusedGapMs')
    if _gap_ms > 0:
      self.refused_gap_counts = max(CarControllerParams.STEER_C0_RETRY_HOLD_FRAMES,
                                    min(2 * CarControllerParams.STEER_C0_REFUSE_ESCALATED_HOLD_FRAMES,
                                        round(_gap_ms / 20)))
    self.refused_cycles = 0        # reset-cycle count in the current refusal saga
    self.refused_gap_frames = 0    # frames of escalated hold in the current gap

    # Motor-torque follow envelope (values.STEER_MT_ENVELOPE): the vendor
    # pyarmor layer's per-frame clamp(apply, mt±W). Default 80 - the replay
    # sweep showed the Guard C misfire cost is flat from W=46 to 200 (7.5-8.9%
    # of session frames clipped, open-loop pessimistic) while W=46 also
    # silences the true-refusal detector and W=80 keeps it. BYDMtEnvelope
    # overrides live (restart to apply); 0 = off = pre-envelope behavior.
    # Clamped below to never be tighter than the echo-guard threshold (a W <=
    # STEER_ERROR_MAX pins |apply - mt| <= W < STEER_ERROR_MAX+1 and the guard
    # triggers on echo_err > STEER_ERROR_MAX - guard C would be unreachable by
    # construction). 0 still means off (pre-envelope behavior).
    self.mt_envelope = _read_int_param('BYDMtEnvelope', CarControllerParams.STEER_MT_ENVELOPE)
    if self.mt_envelope < 0:
      self.mt_envelope = 0
    if self.mt_envelope > 0:
      self.mt_envelope = max(self.mt_envelope, CarControllerParams.STEER_ERROR_MAX + 1)

    # panda TX-gate mirror state (see ACC_MAIN_FALL_MIRROR_S above)
    self.acc_main_hold = 0               # card-loop frames of main-posture absence
    self.panda_controls_allowed = False  # mirrored firmware controls_allowed

    # longitudinal output state: the accel value actually last broadcast on
    # 0x32E (m/s^2, OP units) - the reference the slew limiter ramps from so
    # OP<->radar handovers are continuous, not stepped
    self.accel_cmd_sent = 0.0
    # minimal-brake (over set speed) latch, hysteresis state - see
    # _update_longitudinal (the bare threshold chatters on cluster noise)
    self.min_brake_latched = False
    # post-gate soft-resume window: decel floor right after the session gate
    # re-opens (gas-override exit, radar recovery, brake release). None until
    # the first gate frame: boot has no "previous gate-down", so a session
    # that is already up at startup never counts as a re-open.
    self.resume_soft_frames = 0
    self.long_gate_prev: bool | None = None

  def _update_torque_lateral(self, CC, CS):
    """Default torque path: steer via the LKAS_Output request in ACC_MPC_STATE (790).

    Session architecture is the vendor's, frame-proven on its own drive logs
    (route 00000037, docs_site/op_byd_logs/7--12e_0) - the op_byd build never
    latches the EPS because it never produces a state the EPS rejects:

      activation the EPS's CruiseActivated bit is its session-PHASE flag
                 ("executing now"), raised only after it accepts a session.
                 The vendor streams Active=1 with c=0 for up to 2.9 s and
                 waits - our c-gated build deadlocked for two full drives
                 (route 0000000d: 7218 TX frames, all zero). Stream and
                 wait; the bounded request + hands-light arming keep the
                 waiting phase harmless (root cause 16, corrected).
      idle        Config=3, Active=0, lanes 0/0, request 0 streamed
                  unconditionally (their armed-standby posture)
      engage      3-frame ReqPrepare burst with lanes 2/2, then Active=1
                  ~50 ms later - the EPS ack is NOT waited for (EPS
                  LKAS_Prepared stayed 0 for the vendor's entire drive)
      in-session  request = model demand through the driver limit, full
                  authority: they reach -153 against a +166 driver yank and
                  193 absolute, ~8 sign flips in 27 s (smooth)
      dropout     Active->0 then IMMEDIATELY re-burst and re-activate within
                  60-80 ms (twice in the log, zero EPS complaint)
      disengage   request ramps 52->0 over ~80 ms with lanes still 2/2, lanes
                  drop to 0/0, then Active=0

    Every one of our ten TorqueFailed latches was a state the vendor cannot
    produce: armed-silence from yield-to-zero hesitation, an oscillating
    capped request stream (follow-flip kept the lateral loop open), or a
    dithering cold arm. So there is no defense stack here - full-authority
    output, instant exit-and-retry, and the EPS's own declarations
    (TorqueFailed / SteerErrorCode) as the only hard stops.
    """
    if self.frame % 2 != 0:
      return None

    drv = CS.out.steeringTorque
    demand = int(round(CC.actuators.torque * CarControllerParams.STEER_MAX))
    # Request envelope (root cause 16, corrected): the vendor's own drive
    # never exceeds 193 absolute - INCLUDING its waiting-for-activation
    # phase (up to 2.9 s at Active=1 while the EPS still reports
    # CruiseActivated=0, route 7--12e: 415 waiting frames). The uncapped
    # loop railed at +-300 in exactly that phase (open-loop windup), and the
    # residue on the bus at err=2 is what escalated to err=4 + TorqueFailed.
    demand = max(-CarControllerParams.STEER_MAX_REQUEST, min(CarControllerParams.STEER_MAX_REQUEST, demand))

    # Brake dead-session yield (drive route 4, 394-410 s: while the driver
    # brakes the EPS refuses to enter a lateral session - c=0/mt=0 across 16
    # s - but REMAIN_ACTIVE latActive keeps us armed, so we streamed +-200
    # requests at a rack the EPS would not move while the driver fought the
    # phantom torque by hand). This is NOT the armed-zero latch class (no
    # session was ever accepted, nothing is being held open): ramp the
    # request to zero for the brake+refused window, keep the session frame
    # alive, resume on release (c rose 0.5 s after release, same trace - the
    # EPS never lost the ability to follow, it just declines while braking).
    # Guard B is exempt here too: bounded dormancy is not a dead stream to
    # stand down, and its churn would punch holes in the 0x316 flow.
    brake_yield = bool(CS.out.brakePressed) and not CS.cruise_activated
    # Highway veto: past this speed the retry holds widen to the dev-tici proven
    # values so a stand-down re-arm lands PAST the EPS self-heal band instead of
    # inside it (route17: our fast 0.6/1.2 s holds re-armed into the refusal and
    # propped 8-11 s dead sessions open - dev-tici's 3/6 s never kicked). Below
    # it the low-speed fast holds stay. See values.py for the full reasoning.
    highway = CS.out.vEgo > CarControllerParams.STEER_HIGHWAY_REFUSAL_V
    if brake_yield:
      demand = 0

    # Guard A - opposing-hand yield WHILE THE EPS IS NOT EXECUTING (root
    # cause 17, route 1f: the storm that latched was our demand pinned at
    # +-200 against a 120-229 opposing hand at c=0/mt=0 - we were fighting
    # the driver into an EPS that had refused the session). c=1 is NOT
    # guarded: the vendor out-authorities the driver at full authority in a
    # live session (-153 vs +166, route 7--12e) and standing down mid-fight
    # there would recreate the armed-zero-during-fight latch class that
    # 13b51bb5c4 removed. Output-level veto only - arming is never blocked.
    # 0.1 s entry debounce (the demand loop flips sign legitimately at ~1 Hz,
    # a single-frame opposition must not flap it), hysteresis exit - light
    # hand, same-direction demand, or the EPS taking the session over.
    if self.conflict:
      if CS.cruise_activated or abs(drv) < CarControllerParams.STEER_YIELD_DRV_RELEASE or demand * drv >= 0:
        self.conflict = False
    elif not CS.cruise_activated and demand * drv < 0 and abs(drv) > CarControllerParams.STEER_YIELD_OPPOSING_TORQUE:
      self.conflict_frames += 1
      if self.conflict_frames >= 5:
        self.conflict = True
    else:
      self.conflict_frames = 0

    # Guard B - dead-session timeout (root cause 17: 1f streamed Active=1 at
    # c=0 for ~45 s below 30 km/h; the EPS only ever waits 2.86 s for a
    # session it wants, and it WANTED none). CruiseActivated is the EPS's own
    # "executing" bit: an accepted session shows c=1 within the vendor's wait
    # band. Active=1 + c=0 past STEER_C0_WAIT_FRAMES is a stream into a
    # refusing EPS - exactly the residue that escalates err=2 -> 4. Stand
    # down (the ramp is under the armed-zero band by construction: the
    # silence backstop's measured 0.42 s exit is the same geometry), then
    # hold the retry burst STEER_C0_RETRY_HOLD_FRAMES, released early if the
    # EPS does activate. No assist is lost: at c=0 the EPS was not moving the
    # rack anyway (mt=0 across the whole 1f storm).
    # C4 event arming (2026-12-20 route 39): classify the refusal AT the drop
    # edge instead of waiting for the 1.2 s sit. The refusing EPS pulses act=1
    # for 2 frames every ~0.5-1.9 s (handshake echo, mt=0/err=0), which both
    # resets every duration-based counter below AND aborts a running hold - so
    # on route 39 the fast cycle and the 4 s escalated gap never fired and OP
    # streamed Active=1 into the refusal for the whole saga (14 drops/15 s).
    # Raw act 1->0 while we are still demanding (no brake) IS the refusal:
    # arm the C0 refused trigger immediately. The first cycle still takes the
    # 1.2 s fast hold; from the second refusal on the trigger block escalates
    # to BYDRefusedGapMs. A real session (>= STEER_ACT_BLIP_FRAMES+1 frames,
    # see cruise_activated_real) resets the saga in the block below instead.
    if self.prev_raw_c_act and not CS.cruise_activated and self.lkas_active and not brake_yield:
      # Independent latch: the prepared counter below zeroes itself whenever the
      # EPS does NOT echo LKAS_Prepared, so arming c0_prep_frames here was
      # silently wiped for non-prepared refusals (2026-12-26 review). The edge
      # alone is the verdict - the trigger block consumes this latch.
      self.c0_edge_frames = CarControllerParams.STEER_C0_REFUSE_WAIT_FRAMES
    self.prev_raw_c_act = bool(CS.cruise_activated)

    if self.lkas_active and not CS.cruise_activated_real and not brake_yield:
      self.c0_frames += 1
      # refused-session fast cycle (routes 36/41): the EPS can sit Prepared=1
      # + c=0 for 9-14 s ignoring a saturated request with zero fault bits.
      # LKAS_Prepared echoes our own prepare burst, so prepared+c=0 while we
      # keep streaming means "requested, refused". Only a full Active=0 gap
      # re-arms it (proven by the brake/MADS recoveries) - force the same
      # reset cycle guard B produces, just 7.5x sooner than the 9 s WAIT.
      if CS.lkas_prepared:
        self.c0_prep_frames += 1
      else:
        self.c0_prep_frames = 0
    else:
      self.c0_frames = 0
      self.c0_prep_frames = 0
    refused_now = self.c0_prep_frames >= CarControllerParams.STEER_C0_REFUSE_WAIT_FRAMES or \
      self.c0_edge_frames >= CarControllerParams.STEER_C0_REFUSE_WAIT_FRAMES
    if self.c0_frames >= CarControllerParams.STEER_C0_WAIT_FRAMES or refused_now:
      # C3: first REFUSED cycle uses the fast 1.2 s hold (transient class -
      # routes 36/41 proved the vendor re-arms in 60-80 ms and a one-frame
      # glitch must not cost 4 s); once the saga has survived a full cycle,
      # the EPS is in its self-heal band, so hold BYDRefusedGapMs instead of
      # retrying into the wound. refused_gap_frames lets the DECAY loop below
      # tick the escalated hold instead of the fixed retry hold. The 9 s
      # engage-wait trigger is a different class (never a refused session) -
      # it stands down without arming the escalation.
      if highway:
        # Highway veto: widen past the EPS self-heal band (dev-tici's proven
        # 6 s), and drive it through the refused_gap_frames tick so the decay
        # loop below keeps the full hold instead of dropping to the 1.2 s fast
        # cycle. This is what dev-tici did implicitly and never kicked at speed.
        self.c0_hold_frames = CarControllerParams.STEER_HIGHWAY_C0_RETRY_HOLD_FRAMES
        self.refused_gap_frames = CarControllerParams.STEER_HIGHWAY_C0_RETRY_HOLD_FRAMES
      elif self.refused_gap_counts and refused_now and self.refused_cycles >= 1:
        self.c0_hold_frames = self.refused_gap_counts
        self.refused_gap_frames = self.refused_gap_counts
      else:
        self.c0_hold_frames = CarControllerParams.STEER_C0_RETRY_HOLD_FRAMES
      if refused_now:
        self.refused_cycles += 1
      self.c0_frames = 0
      self.c0_prep_frames = 0
      self.c0_edge_frames = 0
    if CS.cruise_activated_real:
      # session accepted (a SUSTAINED act run, not a 2-frame echo blip) - the
      # refusal saga is over, back to the fast cycle
      self.c0_hold_frames = 0
      self.refused_cycles = 0
      self.refused_gap_frames = 0
      self.c0_edge_frames = 0
    elif not CC.latActive and not CS.out.steerFaultTemporary:
      # driver-side exit (cancel / brake-latch / MADS pause): the next
      # engage is a NEW session request and must start at the fast cycle
      # again, not at an escalated 4 s gap - and it must START at all: the
      # decay ticks below only run on this elif chain's else paths, so a
      # pending c0_hold/refused_gap would freeze across the cancel and
      # re-engage with the burst gated by the stale hold (2026-12-26 review:
      # up to ~6 s of "no assist after SET"). Clear the holds here too.
      # echo_hold_frames is exempt: it decays unconditionally every frame
      # (steer_warning-gated), never across a latActive edge.
      # A fault-driven latActive drop (the C4 watchdog's steerFaultTemporary
      # -> controlsd.py:133) is NOT such an exit - the refusal saga is still
      # in progress there, so the escalation carries across it and the re-arm
      # after the fault clears lands past the EPS self-heal band instead of
      # inside it.
      self.refused_cycles = 0
      self.c0_hold_frames = 0
      self.refused_gap_frames = 0
      self.c0_edge_frames = 0
    elif self.refused_gap_frames > 0:
      # escalated hold ticks here (carstate's EPS frames ≈ our 50 Hz cadence)
      self.refused_gap_frames -= 1
      self.c0_hold_frames = max(self.refused_gap_frames, 0)
    elif self.c0_hold_frames > 0:
      self.c0_hold_frames -= 1

    # Guard C - torque-echo divergence (root cause 18, routes 28/2b 2026-10):
    # the EPS can abort torque mid-session (MainTorque -> 0, SteerWarning -> 1)
    # while still declaring the session active, and the old guard stack saw
    # nothing (err stayed 0, c stayed 1). Our loop then integrated error into
    # a 121->180 open-loop ramp and the EPS answered with err=4 + TorqueFailed
    # - the exact two "LKAS Fault" drives. The vendor's STEER_ERROR_MAX=46
    # check (request vs MainTorque echo) is the missing piece: past it for
    # 0.2 s is "we are demanding, the EPS is NOT delivering" - stand down and
    # hold the retry STEER_ECHO_RETRY_HOLD_FRAMES (0.6 s of warning-free
    # frames; the hold is frozen while SteerWarning is set, so recovery ~=
    # EPS settle + 0.7 s - 2026-12-13 user spec: re-engage ASAP after any
    # dropout). Live-session steering tracks within ~20 counts of
    # lag (28/2b clean traces), so 46 has >2x margin. Scoped to c=1 (the EPS
    # declared it is executing): the vendor's own c=0 WAIT stream carries
    # requests up to 193 with mt legitimately 0 until acceptance (route
    # 7--12e, 415 frames) - clipping that would break the handshake, and it
    # is guard B's domain anyway.
    #
    # The divergence is judged against the recent demand WINDOW, not the
    # instantaneous request (route 36, 2026-12-13): a fast demand swing makes
    # the EPS legitimately lag >46 counts for ~0.4 s - the instantaneous
    # check read that as an abort, stood down, and the refusing-session saga
    # followed. A lagging echo still matches SOME frame in the window; a real
    # abort (mt -> 0 under sustained demand) diverges from all of it.
    self.demand_hist.append(demand)
    if len(self.demand_hist) > CarControllerParams.STEER_ECHO_DEMAND_LAG_FRAMES:
      self.demand_hist.pop(0)
    echo_tracked = len(self.demand_hist) == CarControllerParams.STEER_ECHO_DEMAND_LAG_FRAMES and \
      min(abs(int(CS.out.steeringTorqueEps) - d) for d in self.demand_hist) <= CarControllerParams.STEER_ERROR_MAX
    echo_err = abs(self.apply_torque_last - int(CS.out.steeringTorqueEps))
    if self.lkas_active and CS.cruise_activated and abs(self.apply_torque_last) > 15 and \
       echo_err > CarControllerParams.STEER_ERROR_MAX and not echo_tracked:
      self.echo_frames += 1
      self.echo_ok_frames = 0
      if self.echo_frames >= CarControllerParams.STEER_ECHO_GUARD_FRAMES:
        self.echo_frames = 0
        if highway and not self.yield_stale:
          # Yield-in-place (docs/highway-yield-in-place-plan-2026-12-20.md): do
          # NOT stand the session down. route17 seg36/40/41 all opened with this
          # stand-down's ~0.45 s Active=0 gap, and at speed the EPS treats that
          # gap as a session cancel -> 8-11 s dead rack. The vendor ignores this
          # divergence entirely (STEER_ERROR_MAX defined, never used; SteerWarning
          # force-False "some firmware have it asserted") and commaai/opendbc#3890
          # measured the stock camera pausing torque 40x on one route and resuming
          # on its own (median ~1 s, min 0.08 s, zero faults). So: keep Active=1,
          # ramp the output to zero for STEER_HIGHWAY_YIELD_FRAMES (short enough
          # to stay inside our own measured 0.48 s armed-zero latch band), then
          # soft-start the demand back (vendor STEER_SOFTSTART_STEP ramp). A REAL
          # refusal re-fires this guard and re-yields; after MAX_CYCLES inside the
          # saga window the pause is not transient - latch yield_stale and hand
          # off to the proven hard stand-down (echo_hold = the highway c0 6 s):
          # allow drops, we ramp out and disarm, the Active gap cancels the EPS
          # session, and the stuck watchdog (act 1->0, 0.6 s) + car_events highway
          # tier (0.5 s solid -> soft-disable) pull the driver in - the SAME
          # alert path daf46061b0 proved, just reached only after the probes fail.
          self.yield_frames = CarControllerParams.STEER_HIGHWAY_YIELD_FRAMES
          if self.yield_window_frames == 0:
            self.yield_window_frames = CarControllerParams.STEER_HIGHWAY_YIELD_SAGA_WINDOW_FRAMES
            self.yield_cycles = 0
          self.yield_cycles += 1
          if self.yield_cycles >= CarControllerParams.STEER_HIGHWAY_YIELD_MAX_CYCLES:
            self.yield_stale = True
            self.yield_frames = 0
            self.echo_hold_frames = CarControllerParams.STEER_HIGHWAY_C0_RETRY_HOLD_FRAMES
        elif not highway:
          self.echo_hold_frames = CarControllerParams.STEER_ECHO_RETRY_HOLD_FRAMES
    else:
      self.echo_frames = 0
      # Symmetric recovery debounce: 10 command frames of REAL delivery (live
      # session, meaningful output, echo tracking inside STEER_ERROR_MAX) close
      # the yield saga, so isolated pauses never accumulate toward yield_stale.
      # Not cruise_activated alone: during a genuine refusal act STAYS 1 (mt=0
      # under demand - the route17 pre-gap signature), and not echo_err alone:
      # while yielding we send 0 and a refusing EPS answers 0 - a false match.
      if self.lkas_active and CS.cruise_activated and self.yield_frames == 0 and \
         abs(self.apply_torque_last) > 15:
        self.echo_ok_frames += 1
        if self.echo_ok_frames >= CarControllerParams.STEER_ECHO_GUARD_FRAMES:
          self.echo_ok_frames = 0
          self.yield_cycles = 0
          self.yield_window_frames = 0
          self.yield_stale = False
      else:
        self.echo_ok_frames = 0
    if self.echo_hold_frames > 0 and not CS.steer_warning:
      self.echo_hold_frames -= 1

    # yield-in-place bookkeeping. The saga window rolls down on every command
    # frame and clears the cycle count when it expires (a second pause >10 s
    # after the first starts a fresh saga). Full reset on disarm: lkas_active
    # False is the session-end edge (stale handoff ramp-out, torque_failed,
    # driver exit) - the next engage must start clean.
    if self.yield_window_frames > 0:
      self.yield_window_frames -= 1
      if self.yield_window_frames == 0:
        self.yield_cycles = 0
    if self.yield_frames > 0:
      self.yield_frames -= 1
      if self.yield_frames == 0 and not self.yield_stale:
        # yield released: soft-start the output back (vendor's own engage ramp)
        self.yield_ramp_frames = CarControllerParams.STEER_MAX_REQUEST // CarControllerParams.STEER_SOFTSTART_STEP
    if not self.lkas_active:
      self.yield_stale = False
      self.yield_cycles = 0
      self.yield_window_frames = 0
      self.yield_frames = 0
      self.yield_ramp_frames = 0
      self.echo_ok_frames = 0

    lkas_req_prepare = 0

    # The EPS's CruiseActivated bit (0x318 bit1) is its own session-PHASE
    # flag - "I am executing a session" - not a permission and not the
    # stock-ACC state. Proven in both directions: the vendor streams
    # Active=1 with c=0 for up to 2.9 s waiting for the EPS to activate
    # (route 7--12e), and our own c-gated build streamed pure idle for two
    # full drives (route 0000000d) because the EPS only raises the bit AFTER
    # accepting a session we never sent - a deadlock. So: stream the session
    # and let the EPS activate when it decides; what keeps the waiting phase
    # safe is the bounded request above. The old hands-light arm gate
    # (STEER_ARM_DRV_TORQUE, root cause 15) is GONE: routes 1d/1e 2026-09-30
    # measured it vetoing re-arms for 1.5-4.5 s after every brake release and
    # every cancel+re-SET while the driver was steering (drv 83-182), which
    # the driver read as "no assist until I press RES" - pressing RES only
    # worked because the hand leaves the wheel to reach the stalk (t=162.48:
    # re-armed with no button press). The vendor arms at any hands state and
    # was never latched doing it; the request envelope is the protection.

    # hard stops - declared by the driver (guard A) or the EPS itself (err
    # bits, SteerWarning, and the guard C echo divergence). The
    # vendor otherwise has none: it arms at zero request, steers parking
    # maneuvers at 37+ deg and 1-17 km/h, and out-authorities the driver
    # WHEN THE EPS IS EXECUTING (-153 vs +166 at c=1) - what 1f showed is
    # that past ~140 of OPPOSING hand at c=0 the same stream earns err=4.
    # The brake inhibit is GONE (user decision 2026-09-30 late: braking must
    # not exit lateral control - only main-off does). The EPS's own c-bit
    # semantics already handle the brake-cancel case: guard B bounds any
    # dead-session stream, so the old 0.08-0.12 s re-arm gap after every
    # brake release disappears entirely.
    # panda gate mirror (2026-12-20): with the firmware's controls_allowed
    # down, ANY frame with LKAS_Active=1 - request 0 included - is hard-blocked,
    # so the engage burst must be gated too, not just the torque. Mirror-down
    # degenerates the whole path to the idle echo (Active=0, torque 0), which
    # the firmware accepts regardless; when the mirror recovers, the normal
    # engage burst runs on its own.
    allow = CC.latActive and not CS.out.standstill \
      and not CS.torque_failed and not CS.steer_error and not self.conflict \
      and self.c0_hold_frames == 0 \
      and not CS.steer_warning and self.echo_hold_frames == 0 \
      and self.panda_controls_allowed

    if self.lkas_active:
      if CS.torque_failed:
        # EPS-declared dead: hard cut, no ramp out of an EPS error (it has
        # already latched until ignition-off; there is nothing to be graceful
        # toward)
        new_torque = 0
        self.apply_torque_last = 0
        self.lkas_active = False
        self.silence_counter = 0
      elif allow:
        # armed-silence backstop (see values.py): exit to the retry burst
        # before the measured 0.48 s latch band when the demand loop itself
        # has gone quiet. Yield-in-place is EXEMPT: it deliberately sits armed
        # at zero for STEER_HIGHWAY_YIELD_FRAMES (0.4 s, inside the latch band)
        # probing a paused EPS - the backstop's job is to catch a QUIET DEMAND
        # LOOP, not a commanded yield.
        if self.yield_frames == 0 and abs(self.apply_torque_last) < 2 and abs(demand) < 6:
          self.silence_counter += 1
          if self.silence_counter >= CarControllerParams.STEER_ZERO_EXIT_FRAMES:
            allow = False
        else:
          self.silence_counter = 0
      if allow:
        if self.yield_frames > 0:
          # yielding: hold the output at zero, session frame stays armed
          new_torque = 0
        else:
          new_torque = demand
          # yield-release soft start (vendor STEER_SOFTSTART_STEP): ramp the
          # output from zero instead of stepping to the full demand - the 28/2b
          # err=4 latch class was a demand step into a just-recovered EPS. The
          # ramp also feeds the echo guard a moving apply_torque_last, so a
          # still-refusing EPS re-fires the guard mid-ramp (probe fails fast)
          # instead of only after the ramp completes.
          if self.yield_ramp_frames > 0:
            self.yield_ramp_frames -= 1
            step = CarControllerParams.STEER_SOFTSTART_STEP * \
              (CarControllerParams.STEER_MAX_REQUEST // CarControllerParams.STEER_SOFTSTART_STEP - self.yield_ramp_frames)
            new_torque = max(-step, min(step, new_torque))
        # C2 (docs/refusal-storm-fix-2026-12-14.md): while the driver has
        # hands on (|drv| past the present threshold), cap the commanded step
        # against what we last sent. All five 12-13 mid-drive storms dropped
        # the session at the instant of a large demand step co-incident with a
        # 120-250 hand; the vendor firmware's own 16/frame cap says past that
        # the EPS starts faulting (BYDForceLowTorqueFactor UI text: aggressive
        # torque -> LKAS fault). Clamped here, on the OUTPUT, not on demand -
        # guard A's sign logic must keep seeing the raw loop demand.
        if self.driver_slew_counts and abs(drv) > CarControllerParams.STEER_DRIVER_PRESENT_TORQUE:
          step = self.driver_slew_counts
          new_torque = max(self.apply_torque_last - step, min(self.apply_torque_last + step, new_torque))
      else:
        # stand-down: ramp the request to zero (vendor exit ramps 52->0 over
        # ~80 ms), keep Active=1 until it lands, then disarm. If OP is still
        # engaged and the EPS has not declared a fault, re-burst immediately
        # - the vendor re-arms a dropped session within 60-80 ms.
        new_torque = 0
        if self.apply_torque_last == 0:
          self.lkas_active = False
          self.silence_counter = 0
          if CC.latActive and self.panda_controls_allowed and not CS.torque_failed and not CS.steer_error:
            self.retry_burst = 3
    else:
      if allow:
        # engage/retry burst: 3 frames of ReqPrepare with lanes 2/2, request
        # 0, then activate. No ack wait - the burst itself is the handshake,
        # and no hands wait either (the route 0000000a / 909633 latches that
        # motivated the gate predate the session-architecture rewrite: its
        # rail and oscillation sources are structurally gone, and the vendor
        # arms at any hands state - see the comment block above).
        lkas_req_prepare = 1
        if self.retry_burst == 0:
          self.retry_burst = 3
        self.retry_burst -= 1
        if self.retry_burst == 0:
          self.lkas_active = True
      new_torque = 0

    # mt-follow envelope (values.STEER_MT_ENVELOPE): clip the request into
    # +-W of the EPS MainTorque echo BEFORE the driver-limit stage, matching
    # the vendor chain order (delta -> mt-envelope -> absolute). Gated to the
    # executing session only: c=0 handshake (vendor streams +-193 at mt=0
    # clean for 2.9 s) and yield frames (already zero) must not be clipped;
    # the not-allow path outputs 0 anyway. Monotone toward the echo, sign
    # preserving (the band is symmetric around mt).
    if self.mt_envelope and allow and self.lkas_active and CS.cruise_activated and self.yield_frames == 0:
      mt = int(CS.out.steeringTorqueEps)
      new_torque = max(mt - self.mt_envelope, min(mt + self.mt_envelope, new_torque))

    self.apply_torque_last = apply_driver_steer_torque_limits(
      new_torque, self.apply_torque_last, drv, CarControllerParams)

    # 50 Hz; echo the stock camera's ACC_MPC_STATE so the SETME_* / MPC_State
    # fields match what the DiPilot ADAS domain expects (from-scratch frames
    # fault the camera). The session Config is 3 in EVERY state - idle
    # included - because that is the vendor's own idle posture (lanes 0/0
    # make it standby, not an armed-silent session).
    if CS.cam_lkas:
      return bydcan.create_lkas_request(
        self.packer, CS.cam_lkas, self.apply_torque_last, self.lkas_active,
        lkas_req_prepare, CarControllerParams.STEER_SESSION_CONFIG, (self.frame // 2) % 16)
    return None

  def _update_angle_lateral(self, CC, CS):
    """Experimental angle path: steer via the STEERING_MODULE_ADAS (482) angle request."""
    apply_angle = apply_std_steer_angle_limits(CC.actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                               CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)

    # engage logic tied to the stock LKA button state
    if CS.lka_on:
      self.lkas_active = True
    if not CS.lka_on and not CS.out.cruiseState.enabled:
      self.lkas_active = False

    if CS.out.steeringTorqueEps > 15:
      apply_angle = CS.out.steeringAngleDeg

    lat_active = CC.latActive and self.lkas_active and not CS.out.standstill

    # 50 Hz
    if self.frame % 2 == 0:
      return bydcan.create_can_steer_command(
        self.packer, apply_angle, lat_active, CS.out.standstill, (self.frame // 2) % 16)
    return None

  def _update_longitudinal(self, CC, CS, can_sends):
    """OP longitudinal: transparent replacement of the radar's ACC frames on bus 0.

    Mirrors the vendor build's TX (route 00000037): all three messages at 50 Hz
    unconditionally - ACC_CMD is the radar frame with the acceleration fields
    overridden while engaged, ACC_HUD/ACC_AEB are pure echoes. The stock radar
    keeps owning the session on bus 2, so cruiseState and cancel semantics are
    untouched; the firmware blocks the stock frames bus2->bus0 while the
    LONGITUDINAL safety flag is set.

    Session gate: with the main-on arm latch (carstate) and the panda's
    matching acc_main_on widening, controls_allowed stays up through brake
    cancels and CANCEL standby - permission alone no longer implies a live
    session. The gate follows the vendor op_byd decompile: the radar's own
    bus-2 frame must show BOTH AccControlActive AND AccReqNotStandstill -
    the vendor arms exactly on AccReqNotStandstill ("ACC requesting control,
    not a standstill hold"), which additionally blocks the standstill-hold
    frames that the old AccControlActive-only gate let through. While the
    gate is down (standby / CANCEL / standstill / driver braking) OP
    re-broadcasts the radar frame verbatim instead of commanding.

    The SNG spoofed-RES auto-resume that used to sit next to this method is
    GONE (user decision 2026-10-05: "纵向要激活 ACC 才能控制，设置不应该
    控制"); the vendor gates its own resume injection behind the BYDSnG
    param, which we deliberately left unimplemented - resuming is the
    driver's stalk action.

    Vendor command pipeline (see bydcan.create_accel_command): the plan jerk
    (CC.actuators.jerk, carrot publishes it from long_plan.jTargetNow) drives
    the JerkUpper/Lower envelope, the pre-brake catch-up, the minimal-brake
    behavior bit and the standstill/resume bits. Continuity across the
    gate's yields is kept by accel_cmd_sent: the slew limit ramps from the
    value actually decoded back off our own wire."""
    if self.frame % 2 == 0:
      raw_cnt = (self.frame // 2) % 16
      lcs = CC.actuators.longControlState
      stopping = lcs == LongCtrlState.stopping
      starting = lcs == LongCtrlState.starting
      resume = CC.cruiseControl.resume or starting
      radar = CS.radar_acc_msg
      session_active = bool(radar.get("AccControlActive", 0)) and \
        bool(radar.get("AccReqNotStandstill", 0))
      # panda gate mirror (2026-12-20): CC.longActive lags the firmware's
      # controls_allowed by the whole selfdrived disengage latency, and an
      # AccControlActive=1 sent inside that window is hard-blocked frame by
      # frame (route 00000033: +177 blocked frames in one burst = 3.5 s of
      # missing commands). Gate the ACTIVE claim on the mirror: the demand
      # then flows as a coherent standby relay instead of a hole in the
      # stream, and the slew baseline (accel_cmd_sent) tracks the relayed
      # value so re-engage ramps from what the VCU actually saw.
      long_active = CC.longActive and not CS.out.brakePressed and session_active \
        and self.panda_controls_allowed
      # gate edge -> arm the soft-resume window (see the clamp below)
      if long_active and self.long_gate_prev is False:
        self.resume_soft_frames = RESUME_SOFT_FRAMES
      self.long_gate_prev = long_active
      # vendor: over the set speed (cluster scale) -> ask the VCU for at most
      # a coast/brake and raise the minimal-brake behavior bit. Latched with
      # hysteresis: the 2026-10-05 second drive (1154-1187 s) showed the bare
      # threshold chattering on 0.1-0.2 m/s cluster noise right at the cruise
      # target, and the old post-slew clamp snapped the wire between the
      # demand and 0.00 at ~2 Hz - the sustained 忽加忽刹 sawtooth. ±0.15
      # deadband spreads the cycle out; the clamp below is ramped by the slew.
      MB_ON, MB_OFF = 0.15, 0.15
      # compare on the CALIBRATED scale: cruiseState.speed is now truth-scaled
      # (carstate 2026-12-12), so vEgoCluster (cluster scale, +8.6%) would
      # latch ~10 km/h too early and coast the whole cruise
      if self.min_brake_latched:
        if CS.out.vEgo <= CS.out.cruiseState.speed - MB_OFF or CS.out.vEgo <= 2.5:
          self.min_brake_latched = False
      elif CS.out.vEgo >= CS.out.cruiseState.speed + MB_ON and CS.out.vEgo > 2.5:
        self.min_brake_latched = True
      minimal_brake = self.min_brake_latched

      if long_active:
        demand = CC.actuators.accel
        # no set speed -> never accelerate. Routes 31/2d show the engage frame
        # is (AccControlActive=1, SetSpeed=0) - the radar ramps to its own
        # stored target while OP's plan has no initialized cruise speed, and
        # echoing its AccelCmd is what the driver reads as "速度没设置就一直
        # 往上加". Until SetSpeed lands (1-2 s later in every trace) command
        # hold-or-brake only; the positive half of our accel is clamped.
        if int(CS.adas_msg.get("SetSpeed", 0) if CS.adas_msg else 0) == 0:
          demand = min(demand, 0.0)
        # minimal-brake accel clamp lives HERE (ahead of the slew), not in
        # create_accel_command: crossing the set speed must ramp the demand
        # to coast/brake, not snap it there - bydcan still raises the
        # BrakeBehaviour=1 behavior bit from the same latched flag.
        if minimal_brake:
          demand = min(demand, 0.0)
        # standstill/resume catch-up cap: the plan fires aTarget spikes up to
        # +1.6 m/s² on low-speed no-lead resume (2026-12-12 logs, 10-36 km/h),
        # which the driver reads as 一瞬间加速快. Vendor ACC accelerates off a
        # stop at ~0.8-1.0 m/s² - cap the wire demand during the whole
        # starting/resume phase, inert for highway pid-mode following.
        if resume:
          demand = min(demand, STARTING_ACCEL_MAX)
        # vendor pre-brake catch-up, applied to the DEMAND so the slew limit
        # below ramps it instead of stepping it (bydcan once did this after
        # shaping - the 2026-10-05 roadtest showed why: carrot's plan jerk
        # (jTargetNow) dips below -0.25 on ordinary sign noise, and a moment
        # of powertrain aEgo overshoot then slammed the wire from +0.95 to
        # -0.10 in one frame, ~22 times per 90 s of following - the 顿挫
        # complaint). The guard demand <= 0.0 keeps the vendor's own shape:
        # its planner only ever emits deep negative jerk while already
        # commanding deceleration; a positive accel + negative jerk pair is
        # carrot model jitter, not an under-deceleration to punish.
        jerk_cmd = CC.actuators.jerk
        if (not stopping and not starting and jerk_cmd <= -0.25 and demand <= 0.0 and
                CS.out.aEgo - demand > 0.2):
          demand = min(demand, 0.2 * jerk_cmd)
        # post-gate soft resume: route 00000012 (2026-12-13, 23 gas-override
        # bursts, verified no lead within ±3 s of every release) - re-taking
        # the session after the driver's gas came off drove 1.5-3.9 km/h of
        # overshoot back to the set speed at up to -1.5 m/s^2 (the 松油门忽刹
        # complaint), while the median -0.5 release never drew one. Floor the
        # comfort band for a short window after the gate re-opens; the floor
        # is additionally pinned to the wire baseline so a radar that was
        # already braking through the override is never eased off, and a plan
        # demand deeper than the abort threshold exits the window at once -
        # emergency authority stays with the slew (ACCEL_SLEW_DOWN).
        if self.resume_soft_frames > 0:
          if demand < RESUME_SOFT_ABORT:
            self.resume_soft_frames = 0
          else:
            demand = max(demand, min(RESUME_DECEL_MIN, self.accel_cmd_sent))
            self.resume_soft_frames -= 1
        # slew limit against what is actually on the wire (which, through a
        # yield, was the radar's own command) - see ACCEL_SLEW_* above
        lo = self.accel_cmd_sent - ACCEL_SLEW_DOWN * 0.02
        hi = self.accel_cmd_sent + ACCEL_SLEW_UP * 0.02
        accel = max(lo, min(hi, demand))
      else:
        # echo path: transmit the radar's own frame unchanged
        accel = radar.get("AccelCmd", 0.0) if radar else 0.0

      sent = bydcan.create_accel_command(
        self.packer, accel, CC.enabled, long_active, resume, radar, raw_cnt,
        cruise_standstill=bool(CS.out.cruiseState.standstill), stopping=stopping,
        starting=starting, minimal_brake=minimal_brake, a_ego=CS.out.aEgo,
        jerk=CC.actuators.jerk, force_standby=not self.panda_controls_allowed)
      can_sends.append(sent)
      # the exact value the VCU will act on (post shaping + 0.05/-5
      # quantization, read back from our own frame) is the ramp reference
      self.accel_cmd_sent = float(sent[1][0]) * 0.05 - 5.0
      if CS.adas_msg:
        can_sends.append(bydcan.create_acc_hud_command(self.packer, CS.adas_msg, raw_cnt))
      if CS.aeb_msg:
        can_sends.append(bydcan.create_acc_aeb_command(self.packer, CS.aeb_msg, raw_cnt))

  def _update_panda_gate_mirror(self, CS) -> None:
    """Mirror byd.h's acc_main_on -> controls_allowed (100 Hz card loop).

    raw_main is the same test as the firmware rx hook applies to the stock
    camera's 0x32D on bus 2 (AccOn1 or AccState in {1,2,3,5}); the fall
    debounce is TIME-based here (ACC_MAIN_FALL_MIRROR_S at the 100 Hz card
    rate) instead of frame-based at 50 Hz, biased short as designed above.
    The camera's AccOn1 survives brake-cancel / CANCEL / the radar's 60-110 ms
    session blips by itself, so this mirror is up through everything except a
    real main-off - exactly when the firmware starts refusing our command
    frames and the TX must soft-standby instead of punching holes."""
    acc_main_raw = bool(CS.adas_msg) and (
      bool(CS.adas_msg.get("AccOn1", 0)) or
      int(CS.adas_msg.get("AccState", 0)) in (1, 2, 3, 5))
    if acc_main_raw:
      self.acc_main_hold = 0
      self.panda_controls_allowed = True
    else:
      self.acc_main_hold += 1
      self.panda_controls_allowed = \
        self.acc_main_hold < round(ACC_MAIN_FALL_MIRROR_S * 100)

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []

    # refresh the firmware-gate mirror FIRST: both TX paths below consult it
    self._update_panda_gate_mirror(CS)

    # Transmit the spoofed 0x316 at 50 Hz UNCONDITIONALLY (engaged or not).
    # The camera's own 0x316 is blocked from relaying bus2->bus0 by the
    # firmware fwd hook, so OP is the EPS's only 0x316 source - if we stop
    # transmitting while disengaged, the EPS LKAS subsystem starves and
    # faults the ADAS domain ('check multifunction video controller', EPS
    # SteerWarning latched in real-vehicle logs). Idle frames echo the
    # camera's fields with LKAS_Active=0 / torque 0. The old claim that
    # continuous TX faults the domain only applied to the pre-echo
    # from-scratch frames (missing SETME_* fields). Matches the
    # community-verified BYD_Files controller, which transmits every cycle
    # regardless of engagement.
    steer_send = None
    new_actuators = CC.actuators.as_builder()
    if USE_ANGLE_STEERING:
      if CC.enabled or CC.latActive:
        steer_send = self._update_angle_lateral(CC, CS)
        if steer_send is not None:
          new_actuators.steeringAngleDeg = self.apply_angle_last
    else:
      steer_send = self._update_torque_lateral(CC, CS)
      new_actuators.torque = self.apply_torque_last / CarControllerParams.STEER_MAX
      new_actuators.torqueOutputCan = float(self.apply_torque_last)

    if steer_send is not None:
      can_sends.append(steer_send)

    if self.CP.openpilotLongitudinalControl:
      self._update_longitudinal(CC, CS, can_sends)

    self.frame += 1
    return new_actuators, can_sends
