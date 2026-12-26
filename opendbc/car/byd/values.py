from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, CarParts, SupportType
from opendbc.car.lateral import AngleSteeringLimits


class BydSafetyFlags(IntFlag):
  # experimental 482 camera angle path (Atto 3 style); Song Plus DM-i does not
  # transmit 0x1E2, the default (0) is the 790 LKAS_Output torque path
  ANGLE_STEERING = 1
  # OP longitudinal control (transparent ACC_CMD/ACC_HUD/ACC_AEB replacement).
  # Firmware gates the extra TX whitelist, the 0x32E accel checks and the
  # 0x32D/E/F forward block on this flag, so toggling the param needs no
  # reflash - just an OP restart (boardd re-applies the safety param).
  LONGITUDINAL = 2
  # dashcam forward-only bridge (BYD_PARAM_RELAY_ONLY in the flashed
  # fw_base tree): full bus0<->bus2 relay with all host TX rejected, so a
  # passive device leaves the car electrically at stock. card.py applies it
  # instead of noOutput only when BydFwVersion advertises "-relay" support.
  RELAY_ONLY = 4


# flip to True to use the experimental angle path instead of the default torque path
USE_ANGLE_STEERING = False


class CarControllerParams:
  # UI-only: the BYD cluster over-reads the GPS-anchored (10/9 calibrated)
  # speed by ~8-9% (drive route 4 2026-10-04: cluster 38/48 vs calibrated
  # 35/44 km/h in the two episodes). vEgoCluster is scaled to the cluster so
  # the screen matches the driver's frame of reference; control stays on
  # calibrated truth and never reads this field.
  CLUSTER_OVERREAD = 1.086

  # --- torque path (default) ---
  # EVERY scalar below is taken verbatim from the vendor build's runtime
  # values dump (docs_site/op_byd_data/values.json, the decrypted op_byd
  # opendbc.car.byd.values namespace) - no more hand-reconstruction. The
  # vendor's own real traffic matches them: |torque| p50=67/p90=128/max=193,
  # per-frame steps p99~16 within the Config=3 session (route 00000037).
  STEER_MAX = 300
  STEER_MAX_LOW = 150            # BYD_LOW_TORQUE flag variant (get_byd_torque_limits picks by platform flags)
  STEER_STEP = 2                 # 50 Hz command rate (100 Hz control loop)
  STEER_DELTA_UP = 16            # vendor 16/frame (its firmware caps at 17)
  STEER_DELTA_DOWN = 16
  STEER_DELTA_UP_LOW = 10        # LOW_TORQUE variant
  STEER_DELTA_DOWN_LOW = 10
  STEER_DRIVER_ALLOWANCE = 120
  STEER_DRIVER_MULTIPLIER = 3
  STEER_DRIVER_FACTOR = 1
  STEER_ERROR_MAX = 46           # vs EPS MainTorque echo; python-side reference only
  STEER_ERROR_MAX_UP = 46
  STEER_ERROR_MAX_DOWN = 46
  STEER_ERROR_MAX_HIGH = 150
  STEER_ERROR_MAX_UP_HIGH = 46
  STEER_ERROR_MAX_DOWN_HIGH = 46
  # 24 s of continuous steering triggers the vendor's derate + SDA hands-off
  # nudge (STEER_DEACTIVE_INTERVAL_MS / last_activate_nanos in its controller)
  STEER_DEACTIVE_INTERVAL_MS = 24000
  STEERING_RATE_DEG_LIMIT = 25       # deg/s hard cap (angle path)
  STEERING_ANGLE_DEG_LIMIT = 90      # deg hard cap (angle path)
  STEERING_TORQUE_LIMIT_SPEED = 20   # speed knee in the vendor's torque limit curve
  STEERING_INNER_EPS_SCALE_POINT = 30  # inner EPS scale point in the same curve
  # Armed-silence backstop (ours, not the vendor's - the vendor never sits
  # armed at zero because its demand loop is always steering): our measured
  # 0.48-0.72 s armed-zero latch band, exit to the retry burst before it.
  STEER_ZERO_EXIT_FRAMES = 21  # 50 Hz commands: ~0.42 s armed at |request| < 2 -> exit + re-burst
  # Request envelope (root cause 16, corrected): the vendor's own drive never
  # exceeds 193 absolute - INCLUDING its waiting-for-activation phase (up to
  # 2.9 s at Active=1 while the EPS still reports CruiseActivated=0, route
  # 7--12e: 415 waiting frames). The uncapped loop railed at +-300 in exactly
  # that phase (open-loop windup) and the residue on the bus at err=2 is what
  # escalated to err=4 + TorqueFailed; the vendor ELF also carries
  # HIGH error=200. STEER_MAX=300 stays the EPS absolute limit for the
  # firmware; the controller never emits past this envelope.
  STEER_MAX_REQUEST = 200
  # Low-speed fight guards A+B (root cause 17, route 1f 2026-09-30, doc
  # byd-lateral-lifecycle §七B): the only post-gate-removal latch was a
  # sustained Active=1 ±200 flip storm while the EPS had NOT accepted the
  # session (c=0, mt=0) against a driver holding 120-229 in the opposing
  # direction. The vendor's opposing full authority (-153 vs +166) lived in
  # a c=1 session; a c=0 armed stream fighting a heavy hand is a state it
  # never produced.
  STEER_YIELD_OPPOSING_TORQUE = 140  # yield output when |drv| past this AND demand opposes drv
  STEER_YIELD_DRV_RELEASE = 90       # hysteresis exit: below this, or demand swings same-direction
  # Driver-present demand slew clamp (docs/refusal-storm-fix-2026-12-14.md C2).
  # All five mid-drive storms (route 1e, 12-13) dropped the session at the
  # instant our demand took a large step WHILE the driver's hands were at
  # 120-250 counts - the EPS answered SteerErrorCode=2 ~0.1 s before the
  # act 1->0 fall (and the vendor UI text for BYDForceLowTorqueFactor admits
  # "torque request too aggressive -> LKAS fault"). When |drv| passes the
  # present threshold, the commanded request may move at most
  # STEER_DRIVER_PRESENT_SLEW_MAX counts per 50 Hz command frame - half the
  # vendor firmware's own 16/frame cap, so a clean follow stays untouched
  # while a -200->+200 reversal needs ~1.3 s instead of ~0.15 s. The
  # BYDDriverPresentSlewLimit param scales the window live; 0 disables.
  STEER_DRIVER_PRESENT_TORQUE = 100  # counts of raw SteerDriverTorque = "hands on"
  STEER_DRIVER_PRESENT_SLEW_MAX = 8  # counts/command-frame ceiling while driver-present (400 counts/s)
  STEER_C0_WAIT_FRAMES = 450         # 50 Hz: 9 s at Active=1 with c=0 -> stand down. Vendor wait max
  # 2.86 s (7--12e), our OBSERVED legit waits run to 4.1 s clean / 7.7 s next to an ACC bounce
  # (v2 road test) - 9 s stays clear of every healthy wait while capping the 1f-class stream
  # (45 s) into bounded duty cycles.
  # 2026-12-13 user spec: after ANY lateral dropout the retry must come back
  # ASAP (vendor parity is 60-80 ms). The hold is only a cool-down between
  # retry attempts, not the protection: the stream into a refusing EPS is
  # envelope-capped at +-200 (vendor streams up to 193 for 2.9 s clean), the
  # 1f driver-fight latch class is guard A's output veto, and every retry
  # re-enters the 9 s WAIT window as the primary bound. 1.2 s = 15x vendor
  # parity, 5x faster than the old 6 s, still not back-to-back hammering.
  STEER_C0_RETRY_HOLD_FRAMES = 60    # 50 Hz: hold the retry burst 1.2 s after a c0 stand-down (or until c rises)
  # Refused-session fast cycle (2026-12-13 routes 36/41, doc pass6-pass10):
  # the EPS can drop an executing session mid-drive and then sit at
  # LKAS_Prepared=1 + CruiseActivated=0 for 9-14 s, silently ignoring a
  # saturated request (mt=0, zero fault bits) - the two "横向突然不控车"
  # incidents. Only a FULL Active=0 gap + fresh ReqPrepare burst re-arms it
  # (proven twice: the driver's brake press and the MADS pause both recover
  # within ~0.4 s via exactly that path). The 9 s WAIT above is the right
  # bound for the engage-wait phase, but a prepared-and-refusing session is
  # a different state: cycle it after 1.2 s (ramp 80 ms + hold 1.2 s + burst
  # ~= 2.4 s worst-case dead time, vs the observed 9-14 s).
  STEER_C0_REFUSE_WAIT_FRAMES = 60   # 50 Hz: 1.2 s of Active=1 + c=0 + LKAS_Prepared -> forced reset cycle
  # C3 escalation (docs/refusal-storm-fix-2026-12-14.md, revised design):
  # the 12-13 logs show the EPS's own mid-drive refusal self-heals in a
  # tight 3.5-4.2 s band (route 1e, five samples, no brake input) — the
  # refusal IS the EPS's physiological reset, and a retry that lands INSIDE
  # that window just gets refused again (the old 1.2 s fast cycle retried
  # into the wound: storms ran 8-21 s, 4-22 failed rounds). New geometry,
  # param-gated (BYDRefusedGapMs, ms; 0=off=present behavior until the
  # replay/road A/B passes — No-Go discipline): the FIRST refusal cycle
  # keeps the fast 1.2 s retry (the vendor's own dropout re-burst recovered
  # in 60-80 ms — transients must stay snappy), but a refusal that survives
  # one full cycle escalates every later gap to BYDRefusedGapMs (gray value
  # 4000 ≈ one EPS self-heal period), so round 2's burst lands on a healed
  # EPS. The budget/exit half of the original C4 was folded into the
  # stuck-prepared watchdog (STEER_STUCK_PREP_FRAMES below + the C4
  # err2-lead / curve fast paths in carstate.py) — one honest timer, not two.
  STEER_C0_REFUSE_ESCALATED_HOLD_FRAMES = 200  # 50 Hz: 4.0 s, the measured EPS self-heal period (param ceiling reference)
  # Blip debounce (2026-12-20 route 39): the refusing EPS interleaves 2-frame
  # act=1 handshake-echo pulses (mt=0, err=0) every ~0.5-1.9 s. Raw, each pulse
  # reset the controller's refusal counters and aborted holds, so the C3 fast
  # cycle and the BYDRefusedGapMs escalated gap NEVER fired (route 39 saga at
  # 29-31 km/h churned 14 drops/15 s with Active=0 spans <= 0.52 s). A run of
  # CruiseActivated longer than this is a real session; shorter runs are echo
  # noise and must not touch the refusal state machine. Real sessions are
  # 100s-1000s of frames (route 39: 4026 and 916), two orders of magnitude
  # above the blip - 5 frames (0.1 s) has huge margin both ways.
  STEER_ACT_BLIP_FRAMES = 5          # 50 Hz: 0.1 s
  # C4 curve bypass (carstate StuckPreparedWatchdog): "real curve" = yaw-rate
  # derived curvature past this (1/m; 0.0015 ~= R < 667 m, highway gentle
  # curves run > 1000 m radius) at above STEER_CURVE_EXIT_VMIN (below it the
  # yaw/v ratio is noise-dominated). Same geometry as navd's curvature
  # classification (route_curvature.py uses 1/R thresholds).
  STEER_CURVE_EXIT_K = 0.0015        # 1/m curvature to count as "in a curve"
  STEER_CURVE_EXIT_VMIN = 5.0        # m/s minimum speed for the yaw/v curvature to mean anything
  # Highway refusal fast path (2026-12-20 route17 rlog: seg36/40/41 dead
  # sessions at 90-116 km/h, SOLID prep=1+act=0+mt=0+err=0+warn=0 for 8-11 s,
  # latActive kept up the whole time — the 12-13 build predates the watchdog).
  # Past this speed a silent dead rack drifts 61 m per 2 s at 110 km/h, so the
  # watchdog fires early (HIGHWAY_BYPASS_FRAMES, same geometry as the curve
  # bypass, seen_active-gated identically) and CarEvents shortens the
  # solid-refusal disable horizon to STEER_HIGHWAY_DISABLE_S. Below it, the
  # 2 s alert + 10 s disable stand (low-speed flapping sagas, route 38, proved
  # the patient geometry right — and the escalated 4 s gap stays: these
  # refusals run 10 s+, a short retry gap would just storm into the wound).
  STEER_HIGHWAY_REFUSAL_V = 22.0     # m/s (~80 km/h): route17 onsets all ran 90-116, margin below
  # Highway takeover horizon (2026-12-20, user safety review): the REAL risk of
  # a route17 dead session is not the retry spacing (the EPS refuses everything
  # for 8-11 s regardless - a fast retry buys zero assist time), it is driving
  # under an ENGAGED badge with a dead rack before the driver is pulled in.
  # 3.0 s of stand-down showed = ~110 m at 110 km/h, unacceptable. Past
  # STEER_HIGHWAY_REFUSAL_V the takeover timeline is: watchdog fires at
  # HIGHWAY_BYPASS_FRAMES (0.6 s, gated on a MID-SESSION act 1->0 drop so a
  # slow engage handshake - same signature, up to 2.9 s vendor-accepted - is
  # never mistaken for a kick) then soft-disable STEER_HIGHWAY_DISABLE_S later:
  # the driver is explicitly taking over ~1.1 s (~34 m) after the kick instead
  # of ~3.6 s (~110 m). The counter only runs on a SOLID steerFaultTemporary
  # (it resets whenever the flag clears), so a transient blip cannot disengage.
  STEER_HIGHWAY_DISABLE_S = 0.5      # s of solid steerFaultTemporary at highway speed -> soft disable
  # Highway refusal hold veto (2026-12-20, route17 sendcan cross-check against
  # the dev-tici line which NEVER saw a highway kick). The route17 dead sessions
  # all OPENED with our own Guard C echo stand-down (0x316 Active=0 for ~0.45 s
  # at 97-112 km/h), and the BYD EPS reclaims the LKAS session on a high-speed
  # Active gap, then sits prep=1+act=0 for its 3.5-4.2 s self-heal band. The
  # low-speed fast-reconnect holds (echo 0.6 s / c0 1.2 s, both shortened by
  # f6291568 2026-12-13 02:35 - nine hours before the route17 drive) re-arm
  # INSIDE that band, so each retry is refused again and the dead session is
  # propped open for 8-11 s. Below STEER_HIGHWAY_REFUSAL_V the fast holds stay
  # (routes 38/39 flapping/churn proved patient low-speed re-arm is the right
  # UX). Past it the c0 retry keeps the dev-tici proven 6 s hold so a re-burst
  # lands PAST the self-heal band.
  STEER_HIGHWAY_C0_RETRY_HOLD_FRAMES = 300    # 50 Hz: 6.0 s (dev-tici STEER_C0_RETRY_HOLD_FRAMES)
  # Highway yield-in-place (2026-12-20, docs/highway-yield-in-place-plan-2026-12-20.md).
  # The route17 rlog/sendcan re-read + the vendor source (BYD_Files: STEER_ERROR_MAX
  # defined but UNUSED, SteerWarning force-ignored "some firmware have it asserted")
  # + commaai/opendbc#3890 (stock LKA pauses torque 40x/route and RESUMES ON ITS OWN,
  # median ~1 s, min 0.08 s, never faulting) all say the same thing: the EPS dropping
  # MainTorque mid-session is a NORMAL pause, not a fault - and the stock system's
  # response is to keep the request stream alive and wait. Our Guard C answered with
  # a ~0.45 s Active=0 gap instead, which at highway speed the EPS reads as a session
  # cancel (route17: all three dead sessions opened with exactly that gap; seg36 our
  # withdrawal LEAD the EPS act drop by 44 ms). So past STEER_HIGHWAY_REFUSAL_V the
  # echo guard no longer stands the session down: it YIELDS IN PLACE - output torque
  # ramps to zero, Active=1 keeps streaming (same geometry as the brake_yield dormancy
  # that held zero torque for 16 s on route 4 without a latch), and after
  # STEER_HIGHWAY_YIELD_FRAMES the output soft-starts back (vendor's own
  # STEER_SOFTSTART_STEP=6/frame ramp - no demand step, the 28/2b err=4 lesson). If
  # the EPS still does not deliver, the guard re-fires and re-yields; after
  # STEER_HIGHWAY_YIELD_MAX_CYCLES inside a STEER_HIGHWAY_YIELD_SAGA_WINDOW_FRAMES
  # window the refusal is REAL (route17-class 8-11 s dead session) - latch
  # yield_stale (probing stops, the 6 s highway echo hold loads), the stand-down's
  # Active=0 gap hands off to carstate's StuckPreparedWatchdog (act 1->0, C4
  # err2-lead 0.1 s), whose steerFaultTemporary drives the existing highway alert
  # tier (0.5 s solid -> soft-disable, 3d20aef675) to pull the driver in - there
  # is no interface.py mirror of yield_stale (plan doc implementation note chose
  # the watchdog path; chain pinned by test_byd_alert_chain on the real route
  # 0000001b seg18 fixture). Honest timeline at 110 km/h: transient pause <=1 s invisible;
  # real refusal ~2.8 s to an explicit takeover, instead of an 8-11 s silent dead
  # rack. Low speed is untouched: the 0.6 s echo stand-down stays (routes 38/39).
  #
  # YIELD_FRAMES is capped by our OWN armed-zero latch measurement (see
  # STEER_ZERO_EXIT_FRAMES: sitting armed at |request|<2 latches past 0.48-0.72 s,
  # the TorqueFailed class from the 2026-10 drives). 20 frames (0.4 s) includes
  # the ~0.2 s ramp-down at 16/frame, so the armed-zero HOLD is ~0.15-0.25 s -
  # inside both the 0.42 s silence-backstop budget and the 0.48 s latch band.
  # The stock resume median is ~1 s (#3890), so a healthy pause costs 1-3 gentle
  # probe cycles, not one long sit.
  STEER_HIGHWAY_YIELD_FRAMES = 20             # 50 Hz: 0.4 s yield window (ramp-down included) before the auto probe
  STEER_HIGHWAY_YIELD_MAX_CYCLES = 3          # yields inside the saga window before declaring a real refusal (yield_stale)
  STEER_HIGHWAY_YIELD_SAGA_WINDOW_FRAMES = 500  # 50 Hz: 10 s rolling window for the cycle count
  STEER_SOFTSTART_STEP = 6                    # vendor STEER_SOFTSTART_STEP: output ramp per command frame after a yield release
  # Stuck-prepared driver alert (2026-12-13 14:14, route 0000001b seg11):
  # the guard-B reset cycle ran EXACTLY as designed against the stuck EPS
  # (1.2 s detect -> 80 ms ramp -> ~0.9 s Active=0 silence -> fresh burst,
  # every ~2.4 s) and the EPS still refused EVERY burst - sat at
  # Prepared=1 + c=0 + mt=0 for ~30 s while the driver, unwarned, took ~12 s
  # to notice a 1.4 m line-crossing drift. Only driver input (brake / wheel
  # torque) unsticks it. Normal engage waits run Prepared=0 (route 36), and
  # brake refusals are legal for 16 s under braking (route 4) - so after
  # 2.0 s of this exact signature (brake-excluded, EPS-frame counted) op
  # declares steerFaultTemporary: the driver gets the audible
  # steerTempUnavailable alert, lateral stands down, and the saturated
  # +-200 stream into the refusing EPS stops (the residue that escalates
  # err=2 -> TorqueFailed latch). 100 EPS frames = 2.0 s at 50 Hz.
  STEER_STUCK_PREP_FRAMES = 100      # 50 Hz EPS frames: 2.0 s of Prepared=1 + c=0 + mt=0 (no brake) -> steerFaultTemporary
  # The vendor streams Config=3 in EVERY session state - idle included
  # (route 00000037: 16 s of Cfg=3/Act=0/lanes 0/0 standby at boot, and
  # between every session). Lanes 0/0 make it standby, not an armed-silent
  # session; the "Config=3 idle latches" reading came from our early
  # from-scratch frames that missed the SETME_* fields.
  STEER_SESSION_CONFIG = 3
  # driver torque for steeringPressed (raw EPS scale: hands-off noise <50,
  # light grip 60-150; the vendor has no equivalent - openpilot-ism)
  STEER_THRESHOLD = 80  # TODO(Song Plus DM-i): calibrate
  # analog pedal press threshold (signals carry 0.01/unit; >0.01 = one count
  # of idle noise - see the routes 2d/31 override-flap log). 0.05 = 5 counts.
  PEDAL_PRESS_THRESHOLD = 0.05
  # torque-echo divergence guard (root cause 18, routes 28/2b 2026-10): the
  # two "LKAS Fault" latches were both preceded by the EPS silently aborting
  # torque (MainTorque -> 0, SteerWarning -> 1, SteerErrorCode still 0,
  # CruiseActivated still 1) while our request ramped 121->180 open-loop for
  # 0.4-0.7 s until err=4 + TorqueFailed latched. The vendor's own values
  # carry exactly this check (STEER_ERROR_MAX=46 vs the EPS MainTorque echo);
  # we never had it python-side. Stand down when our last applied request
  # and the EPS echo diverge past it for STEER_ECHO_GUARD_FRAMES command
  # frames (0.2 s) - real steering lags the request by <=20 counts (win28
  # trace), a refusing/aborted EPS sits at 0 while demand grows - then hold
  # the retry STEER_ECHO_RETRY_HOLD_FRAMES. 2026-12-13 user spec: re-engage
  # ASAP after a dropout. The hold is FROZEN while SteerWarning is set
  # (carcontroller decrements only on warning-clear frames), so the warning
  # cycle itself is not what the hold sizes for - 0.6 s of healthy frames
  # after the EPS settles is the margin (one full vendor warning cycle),
  # then the ~60 ms re-burst. Total recovery ~= EPS settle + 0.7 s, vs the
  # old settle + 3 s. The allow gate's not-SteerWarning check stays the
  # real gate; guard B's 9 s WAIT stays the outer backstop for the
  # sustained-c=0 case.
  STEER_ECHO_GUARD_FRAMES = 10
  STEER_ECHO_RETRY_HOLD_FRAMES = 30
  # Echo tracking window (2026-12-13 route 36 false positive): a fast demand
  # swing (0.67->0.32 in 0.3 s) makes the EPS legitimately lag the request by
  # >46 counts for ~0.4 s - the old instantaneous |apply - echo| check read
  # that as a mid-session abort, stood down, and the refusing-session saga
  # followed. A real abort (mt -> 0 under steady demand) diverges from the
  # ENTIRE recent demand window; a lagging echo still matches some frame
  # within it. 15 frames = 0.3 s of EPS tracking lag.
  STEER_ECHO_DEMAND_LAG_FRAMES = 15

  # Motor-torque follow envelope (docs/highway-yield-in-place-plan-2026-12-20.md
  # supplement / vendor pyarmor layer §5: clamp(apply, mt±STEER_ERROR_MAX)).
  # The vendor's OP adaptation layer pins EVERY frame's request inside
  # +-STEER_MT_ENVELOPE counts of the EPS MainTorque echo, so the request can
  # never run ahead of what the EPS is actually doing: an EPS "nap" (gradual
  # throttle-down to zero torque on small highway corrections - 333 measured
  # windows 2026-12-20, 94% self-healing, driver-hand independent) drags the
  # envelope down with it instead of opening a >46-count echo divergence,
  # and the counterfactual replay (136 segments, 324 944 session frames)
  # showed the Guard C misfire episodes (p50 9.9 s, max 58.6 s) drop to zero
  # while genuine refusals STILL fire the guard (mt pinned 0 under a real
  # cornering demand keeps the clamped request past +46 -> guard intact at
  # W=80; W=46 would silence the detector too - tested, rejected).
  # Monotone-pessimistic by construction: the clamp only pulls the request
  # TOWARD the echo, never past it, so it cannot cause over-steering.
  # Applied only while the session is executing (c=1, non-yield, allow): the
  # c=0 handshake streams full request with mt=0 by design (vendor 193-flow)
  # and a yield frame already outputs zero. Widen/disable live via the
  # BYDMtEnvelope param (counts; 0 = off = pre-envelope behavior), read once
  # at init like BYDRefusedGapMs.
  STEER_MT_ENVELOPE = 80

  # --- angle path (experimental 482), vendor tables verbatim ---
  ANGLE_RATE_LIMIT_UP = ([5., 10., 15.], [0.5, 2.0, 3.0])
  ANGLE_RATE_LIMIT_DOWN = ([5., 10., 15.], [0.5, 2.0, 3.0])
  ANGLE_RATE_LIMIT_UP_LOW = ([5., 10., 15.], [0.25, 1.0, 1.5])
  ANGLE_RATE_LIMIT_DOWN_LOW = ([5., 10., 15.], [0.25, 1.0, 1.5])
  ANGLE_LIMIT_UP = 220           # raw actuator units of the vendor's angle path
  ANGLE_LIMIT_DOWN = 220
  ANGLE_LIMIT_UP_LOW = 50
  ANGLE_LIMIT_DOWN_LOW = 50
  ANGLE_ERROR_ALLOWED = 5
  ANGLE_ERROR_ALLOWED_LOW = 2.5
  ANGLE_ERROR_MAX = 5
  # openpilot angle-path struct, built from the vendor tables above
  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    STEERING_ANGLE_DEG_LIMIT,
    ANGLE_RATE_LIMIT_UP,
    ANGLE_RATE_LIMIT_DOWN,
  )

  # coefficients of the vendor's siglin torque-FROM-LATERAL-ACCEL model (NOT a torque limit -
  # see docs/byd-lateral-vendor-model.md; interface.py wires this into torque_from_lateral_accel).
  # row = (f1 sigmoid steepness, f2 sigmoid amplitude, f3 left linear gain, f4 speed knee kph,
  #        f5 left balance factor, f6 right balance multiplier, f7 right linear gain)
  # ours is the Song Plus DM-i 22 row, verbatim from the vendor's values.py runtime dump
  NON_LINEAR_TORQUE_PARAMS = {
    'BYD_SONG_PLUS_DMI_22': [14.99976405, -0.55974149, 0.09633187, 12.47500536, 2.99999827, 1.49999146, 0.06850084],
  }

  # --- longitudinal (OP ACC_CMD), from the decrypted op_byd build and its
  # real-vehicle TX frames (route 00000037, docs_site/op_byd_logs) ---
  ACCEL_MIN = -4.0           # vendor ACCEL_MIN (opendbc base is -3.5)
  ACCEL_MAX = 2.0            # vendor ACCEL_MAX; raw 140 = +2.0 was the TX cap
  COMFORT_BAND_UPPER = 0.1   # sent only while accel >= 0 (route 37: band 0.1/0.05)
  COMFORT_BAND_LOWER = 0.05
  JERK_UPPER_LIMIT = 1.0     # raw 5; 692/697 active frames in route 37
  # raw 46; vendor clip(jerk, -4, -0.8) with no plan jerk available to us, so the calm-floor value
  JERK_LOWER_LIMIT = -0.8
  MIN_START_ACCEL = 0.2      # vendor: can_accel = max(0.2, can_accel) on resume
  STOP_ACCEL = -4.0          # vendor: adas TOO_CLOSE -> ACCEL_MIN

  def __init__(self, CP):
    pass


@dataclass
class BYDCarDocs(CarDocs):
  package: str = "DiPilot"
  car_parts: CarParts = field(default_factory=CarParts)
  # community port, not validated by comma
  support_type: SupportType = SupportType.COMMUNITY


@dataclass(frozen=True)
class BYDCarSpecs(CarSpecs):
  # specs cross-checked against the working vendor build's live carParams
  # (route 00000037): mass=1926, steerRatio=19.5
  centerToFrontRatio: float = 0.44
  steerRatio: float = 19.5
  mass: float = 1926.


@dataclass
class BYDPlatformConfig(PlatformConfig):
  # Bus.radar reuses the pt dbc file: the Song's only usable forward-traffic
  # summary is 0x32D ACC_HUD_ADAS on bus 2 (see radar_interface.py and
  # docs/byd-lane-change.md §8.5 - no target-level stream exists on any
  # recorded bus), and that message is defined in byd_general_pt.
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'byd_general_pt',
                                                     Bus.radar: 'byd_general_pt'})


class CAR(Platforms):
  BYD_SONG_PLUS_DMI_22 = BYDPlatformConfig(
    [BYDCarDocs("BYD Song Plus DM-i 2022")],
    BYDCarSpecs(mass=1926., wheelbase=2.765),
  )


DBC = CAR.create_dbc_map()

# ratio between the wheel speed sensor and the real speed.
# Measured on the real car, 2026-10-02/03 road tests: GPS vs ESP_SPEED (0x1f0
# byte 4, "1 km/h/bit") over ~19k one-second samples across 6 boot sessions
# (0000002a/2b/2c/2d/31/32): true/GPS ratio p50 = 1.112-1.118, flat from
# 20 to 120 km/h (0-20 and the cluster side aside). The ESP encodes
# VehicleSpeed at 0.9 km/h per bit, not 1.0 - a raw 65 is 72 km/h true,
# which is what made "set 65 -> actually ~76 on the cluster" (cluster adds
# its usual ~+4%). 10/9 corrects vEgo to true speed.
HUD_MULTIPLIER = 10 / 9

# HUD-synthesized radar lead: gap-bar midpoint distances, meters (bar 1=near
# .. 7=far, per 0x32D LeadingDistance VAL_ semantics of SetDistance 1BAR..4BAR).
# SEMANTICS (2026-10-19): the bars are TIME-GAP bands, not fixed distances -
# bar-flip regression gives tau {0.71, 1.02, 1.4} s at the pinned u=0.25, so a
# static meters map is only shape-true at one speed. Keep this table as the
# LAST-RESORT fallback (0x109 silent); the primary synthesized lead uses the
# continuous 0x109 b7 distance (see RADAR_DIST_SCALE_DEFAULT below).
# 415 logged segments (0.9M lead frames, docs §8.5.7) only ever show bars 1-4
# (0.4% / 9.7% / 39.9% / 50.0%; 0/5/6/7 never observed).
#
# COLLISION REGRESSION (2026-10-21, byd-offline-prep A): fitted the HUD bar
# (0x32D LeadingDistance) against the measured 0x109 b7*u distance over all 415
# segments (window: AccState 2/3/5 + HasLead=1 + presence==7 + 2<=b7<=245 +
# vEgo>1; script local_docs/byd/offline_prep_2026-10-21/hud_bar_fit.py, output
# hud_bar_fit.json). NO bar met the spec gate (>=60 s AND cross-route median
# spread <=15%): bar1 had only 58 s on a single route; bars 2/3/4 cleared the
# sample-time gate but cross-route spread was 105% / 72% / 80%, and the median
# drifts monotonically with vEgo within a bar (bar4: 14 m @ 1-5 km/h -> 45 m @
# 20-40 km/h). The V0 dry-run independently confirms the mismatch: the HUD
# fallback point's dRel minus the same-timestamp b7*u residual is median
# -14.75 m (route2--40), i.e. this table systematically OVER-states the true
# gap. So the bars are time-gap bands (tau), NOT distance - the meters table is
# UNCALIBRATED and these values are retained ONLY as the last-resort
# position-only fallback shape (measured=False, radard never consumes it).
# V2 must still calibrate on-road with a real ruler; a single-value meters table
# is structurally the wrong shape (see the 档×速 two-dimensional upgrade proposal
# in openspec/changes/byd-radar-synth-lead-port/observations.md).
RADAR_HUD_BARS_TO_M: dict[int, float] = {1: 6.0, 2: 13.0, 3: 22.0, 4: 35.0,
                                         5: 50.0, 6: 70.0, 7: 90.0}

# 0x109 b7 distance scale u [m/count], PINNED (owner decision 2026-10-19,
# road-test closed 2026-11-22: 53k radar-vs-vision lead pairs fit
# ratio = d/(d+1.9) - constant reference offset, zero proportional error;
# feet hypothesis 0.3048 rejected at +22% proportional; the BydRadarDistScale
# raw param and its Developer-panel entry were removed). The gap monitor is
# scale-free (counts space); only this meters-side synthesis consumes it.
RADAR_DIST_SCALE_DEFAULT = 0.25
