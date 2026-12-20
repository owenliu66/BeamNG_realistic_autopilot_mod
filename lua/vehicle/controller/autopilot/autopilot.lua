-- ============================================================================
--  autopilot / lua/vehicle/controller/autopilot/autopilot.lua
--
--  PATH A (mechanical): the autopilot steers the car by applying TORQUE to the
--  physical steering wheel, through the game's own force-feedback path.
--
--      hydros.setExternalForce(tau)
--        -> FFBcalc: forceAtWheel = wheelFFBForceCoefCurrent
--                        * (vehicleFFBForceCoef * wheelDispl * wheelPowerSteeringCoef
--                           + tau)
--        -> smoothed, compressed, softlocked, clamped to curForceLimit
--        -> sendForceFeedbackFun(obj, FFBID, forceAtDriver, 0, 0, 0)
--        -> the wheel hardware turns -> input.state.steering.val changes
--        -> hydros command chain -> steering beams -> road wheels
--
--  Nothing here overrides the steering input, so the driver keeps full
--  authority and can simply take the wheel back.
--
--  Servo law (on a servo sub-step, see cfg.servoHz):
--      e      = ref - thetaW                       [normalized lock units, +-1 = +-lock/2 deg]
--      edot   = refRate - thetaW_dot               [normalized units / s]
--      roadF  = forceAtDriver - sign*force         [the CAR's own steering reaction, game force]
--      cmd    = sat( Kp*e + Kd*edot + Kff*refRate + Integ - ffbCancel*roadF/sign , forceMax )
--               then slew-limited. Integ has conditional anti-windup (see servoStep).
--  When the servo is DISARMED, a SEPARATE fraction cfg.ffbCancelIdle (menu $ap_ffbi) still
--  feeds the car's reaction back through the FFB path (pure feedforward, no PID/integral):
--  manual road-feel scale / power steering. See the idle branch in servoStep.
--
--  Console (vehicle Lua, Ctrl+~):
--      autopilotCtl.wiggle(0.08, 0.5, 8)     -- sine reference: amp, Hz, seconds
--      autopilotCtl.step(0.15)               -- step reference (for system ID)
--      autopilotCtl.hold(0.0)                -- fixed reference
--      autopilotCtl.disarm()                 -- release (tau -> 0)
--      autopilotCtl.tune(kp, kd, kff, forceMax, slewMax, ki, intMax, ffbCancel, ffbCancelIdle)
--      autopilotCtl.metrics()
--      autopilotCtl.record(true|false)       -- CSV next to this mod
--      autopilotCtl.tap(false|true)          -- physics tap on/off (see PHYSICS TAP)
--      autopilotCtl.sliders()                -- tuning-menu records vs live cfg
-- ============================================================================

local M = {}

-- ---------------------------------------------------------------------------
--  configuration (jbeam-overridable: put these in the controller section row)
-- ---------------------------------------------------------------------------
-- DEFAULTS BAKED IN 2026-12-16 (session 6b) from the at-speed �0.20 sweep (HANDOVER.md �5.10c):
--   kp 50, kd 5, ki 30, intMax 8, ffbCancel 0.7, forceMax 10, slewMax 150, posFilterHz 20
--   NAV: maxWheelAngle 45, minLookahead 5, laK 2, laA 0.8, hdKslip 0.2, hdKslipD 0.2, hdKi 0, hdKd 0.1,
--   hdDerivHz 100, hdMax 0.9, dMode 1, slipSpdMin 2, slipSpdFull 10.
--   RE-BAKED 2026-12-20 (session 15e) from the player's live drive tuning, kept in step with the jbeam
--   `variables` defaults. The 6b servo-sweep values below are the historical servo baseline; the driving-
--   tuned values above supersede them (kd 8->5, ki 10->30, ffbCancel 1->0.7, slewMax 60->150).
-- Measured on BeamNG 0.41 / ETK 844 / Logitech G29 / map smallgrid, 60 km/h, �0.20 norm
-- square wave at 0.2 Hz, 24-34 edges per set: settle 1.10[1.24] s, ssErr 0.0019 norm,
-- asymmetry 0.0008 (eliminated), IAE 0.317, 7.7% saturation at step edges.
-- Supersedes the �5.8 parked winner (kp45 kd8 ki0 intMax3) which was sluggish at speed
-- (settle 2.41s, ssErr 0.011, 4.6% asymmetry). The at-speed set is the correct default
-- because the autopilot's primary use case is driving, not parking.
-- These are the FILE defaults. The tuning-menu sliders (the part jbeam's `variables`
-- section) and any vehicle config preset override them per vehicle, so keep all three in
-- step -- a preset carrying old values silently wins over everything here.
local cfg = {
    kp       = 50.0,   -- FFB units per normalized lock unit of error
    kd       = 5.00,   -- FFB units per normalized lock unit / s
    kff      = 0.0,    -- feed-forward on reference rate (never swept, section 5.3.6)
    -- Integral term. Needed because the load is not symmetric: caster / positive trail
    -- makes the car self-centre as soon as it is actually driving, and the steering
    -- column has a static friction bias, so a pure PD leaves a steady-state offset.
    -- A Coulomb (stiction) plant plus an integrator is the classic LIMIT CYCLE pair, so
    -- the integral is frozen whenever the command saturates and clamped to intMax.
    -- ki = 0 is a MEASURED result, not an omission: parked, ki=0 beat ki=1.5 on both
    -- steady-state error and settle tail (winner max settle 0.80 s vs 2.12 s with ki=1.5).
    -- A Coulomb/stiction plant plus an integrator is a limit-cycle pair. If driving later
    -- needs a trim term, the best integral setting tried was ki = 1.5 with intMax = 3.
    ki       = 30.0,   -- game force per (normalized lock unit * second)
    intMax   = 8.0,    -- hard clamp on the integral term, game force units (anti-windup)
    -- The car's own steering reaction (caster self-centring, tyre scrub, column
    -- friction) is reconstructed from the FFB force the game already computes and can be
    -- cancelled by the servo. 0 = full road feel, 1 = transparent wheel (the DEFAULT now).
    -- A/B at identical gains (kp30 kd5): settle 0.54 s vs 2.48 s, ssErr 0.0071 vs 0.0517.
    -- It only works because roadFSrc = 1 feeds it the MEASURED tap value (section 5.7).
    ffbCancel= 0.7,    -- 0..1 fraction of that reaction to null out WHILE THE SERVO RUNS
    -- Manual / servo-OFF road-feel scale. The autopilot always uses ffbCancel above; this
    -- is an INDEPENDENT fraction applied only when the servo is disarmed, so the player
    -- keeps their preferred feel while driving by hand. Pure feedforward from the measured
    -- tap term (no PID, no integral), so it never fights the driver or winds up.
    --   0 = full road feel (the historical behaviour: release to zero torque when disarmed).
    --   1 = transparent wheel = power steering: caster self-centring, tyre scrub and column
    --       friction removed. CAVEAT: this also removes on-centre feel and self-centring,
    --       and the game's always-on FFB damper (hydros.lua:237-257) is NOT cancelled and
    --       is still felt. Mid values are the power-steering compromise. Default 0 = no
    --       change until the player asks for it.
    ffbCancelIdle = 0.0,
    roadFMax = 6.0,    -- sanity clamp on the reaction estimate, game force units
    -- Which estimate of the car's reaction the feedforward uses.
    --   1 = PHYSICS TAP value (default). Measured at the hydros.lua:213 summing junction,
    --       in the SAME domain our own externalForce lands in, so cancelling it is exact
    --       in that domain. Immune to the game's smoothing, damping, softlock, compression
    --       and to the FFB response-correction curve (hydros.lua:235/554).
    --   0 = the old forceAtDriver reconstruction. Kept for A/B comparison and as the
    --       fallback when the tap is not installed.
    -- MEASURED 2026-12-16 (793 rows, square wave, parking): the reconstruction has zero
    -- mean bias but p90 error 1.08 game force units, against a disturbance of only 1.33
    -- RMS -- i.e. with ffbCancel=1 the driver feels the estimation error instead of the
    -- road. That is why toggling Road Feel Cancel felt like nothing.
    roadFSrc = 1,
    -- Command domain is the GAME'S wheel force (the number the wheel driver sees,
    -- 0..10), NOT the raw externalForce argument. The summing junction is exact (read off
    -- the 0.41 source at hydros.lua:213, not a fit):
    --     forceAtWheel = coefCurrent * (kveh * wheelDispl * kps + externalForce)
    --       kveh = vehicleFFBForceCoef = v.data.input.FFBcoef * 1.2  (hydros.lua:44, :605)
    --       kps  = wheelPowerSteeringCoef                            (hydros.lua:16, = 1)
    --       coefCurrent = wheelFFBForceCoefCurrent                   (hydros.lua:15, :394)
    -- A previous revision of this comment claimed "coefCurrent*(12*wheelDispl + ext)".
    -- That is WRONG: factoring coefCurrent out leaves kveh*kps = 1.2 at default FFB
    -- settings, not 12. Do not tune against that number. The PHYSICS TAP block now
    -- measures this term directly, so these constants no longer have to be inferred.
    -- coefCurrent ~= 30 at parking speed and ~= 300 at speed, so a raw
    -- externalForce of 0.35 is ALREADY full scale at parking speed and 10x over
    -- scale at speed. applyTau() divides by coefCurrent, which makes kp/kd/forceMax
    -- speed-independent and physically meaningful.
    forceMax = 10.0,   -- wheel force ceiling, game units (10 = hardware FFB max). At
                       -- parking speed the tuned set still only saturated 1.6% of samples,
                       -- so 10 is headroom rather than a demand. This knob describes the
                       -- WHEEL hardware, not the car (section 5.1).
    -- Fraction of curForceLimit we are allowed to ask for. 1.0 = full authority, no
    -- margin (player decision 2026-12-16: "I don't see any reason to not apply max
    -- force"). Consequence to remember: forceAtDriver is ONE signal on ONE rotor, so at
    -- full authority we can saturate the game's own clamp, and while it is saturated the
    -- driver's own contribution (the kveh*wheelDispl term) is clipped -- i.e. driver
    -- override authority is reduced exactly when we are pulling hardest. The old 0.70
    -- kept us in the linear region. Set back to 0.70 if the wheel ever feels like it
    -- stops responding to the driver while the servo is armed.
    headroom = 1.0,
    tauMax   = 3.0,    -- legacy alias, superseded by forceMax
    -- slewMax 12 -> 60 was one of the largest wins in the sweep: at 12 the square-wave run
    -- was SLEW-limited, not authority-limited (forceCmd peaked +-5.2 against a ceiling of
    -- 10, 0/793 rows saturated, and simply ramping to full force cost ~0.42 s). 60 game
    -- units/s = full scale in 0.17 s. It is now also a slider ($ap_slew) so it survives a
    -- respawn instead of silently reverting.
    slewMax  = 150.0,  -- wheel force ramp, game units / s
    deadband = 0.0015, -- normalized lock units (~0.4 deg at 510 deg lock)
    rateHz   = 50,     -- recorder sample rate
    -- PHYSICS TAP: install a read-only hydros.testHook so the road term is MEASURED
    -- instead of reconstructed from forceAtDriver. 1 = install, 0 = never touch hydros.
    -- It cannot change any force; the contract is documented at the tap definition.
    physicsTap = 1,
    -- PID TEST TRACK (the menu's OFF/ON switch, $ap_pid). 0 = off, 1 = on. When on, the
    -- servo tracks a square wave about center: trackHz, +-%trackAmp of normalized lock.
    -- Defaults: 0.2 Hz between -25% and +25% of lock.
    pidTrack      = 0,
    trackHz       = 0.2,   -- square-wave frequency, Hz (50% duty)
    trackAmp      = 0.25,  -- amplitude in normalized lock units (0.25 = +-25% of lock)
    -- How long one triggered run lasts. 0 = INDEFINITE: the run keeps going until the
    -- switch is flipped OFF (or disarm() is called). The menu switch is the normal way to
    -- stop it. A positive value bounds the run, which is useful for scripted measurement.
    trackDur      = 0.0,   -- s; 0 = run until switched off
    -- NOTE: there is deliberately NO speed gate on the test track. One was added
    -- (trackMaxSpeed = 3 m/s) and removed at the player's request on 2026-12-16, because
    -- it stopped the sweep above ~11 km/h. The square wave therefore keeps sweeping while
    -- the car is moving, and the car will steer with it. Physical limit for reference
    -- (HANDOVER §4.2, k(v) = 8.0 + 1.61v): holding 0.25 norm needs 0.25*k(v) of force,
    -- so with forceMax=3 it is untrackable above ~9 km/h and with forceMax=10 above
    -- ~34 km/h (delivered force). Above that the servo simply loses control authority --
    -- the wheel goes limp rather than being clamped. Use ffbCancel to keep authority at
    -- speed, or disarm() before driving.
    -- Slider sync rate (M2c). The player-facing gains live in the game's per-vehicle
    -- TUNING MENU (the part jbeam's `variables` section); the engine keeps the live
    -- value in v.data.variables[<name>].val, so polling makes sliders take effect
    -- while driving, with NO respawn. See the TUNE_MAP block below.
    tuneSyncHz = 5,
    -- Servo runs on a fixed sub-step. Physics runs at 2 kHz (measured dt = 0.0005 s)
    -- while the FFB output to the wheel driver is throttled to 200 Hz wall clock, so
    -- a 100 Hz servo keeps the derivative path well away from that aliasing band.
    servoHz    = 100,
    -- 20 Hz is the corner the tuned set was measured with. It was inherited from the
    -- preset and never swept, so read it as "consistent with these gains", not optimal.
    -- It sets the noise floor on the D term and therefore interacts with kd: if the servo
    -- jitters, lower this before lowering kd.
    posFilterHz = 20,  -- position pre-filter corner; rate is derived from FILTERED position
    rateLimit  = 12.0, -- physical sanity clamp on wheel rate (norm lock units/s = 5400 deg/s at G29)
    dtMin      = 1e-4, -- reject pathological physics dt (pause / reset / hitch frames)
    dtMax      = 5e-2,
    -- MEASURED: hydros.debugDraw() calls resetFFBSmoother() whenever
    -- obj:getRealdt() > 1/10 s, which pins curForceLimit near zero and removes ALL
    -- torque authority. That is what happens when the window is unfocused/minimized
    -- (BeamNG also pauses the sim on focus loss). We refuse to hold a stale command
    -- across such a stall, so the wheel never gets slammed when focus returns.
    realdtMax  = 0.09,
    cflMin     = 0.5,  -- below this curForceLimit there is no usable authority
    -- MEASURED on 0.41 + Logitech G29: a POSITIVE externalForce drives the wheel to
    -- NEGATIVE steering. The game's FFB signal is the reaction torque the road applies
    -- to the wheel, so driving the wheel requires the opposite sign. sign = -1 makes the
    -- servo law above intuitive (positive tau -> wheel toward positive).
    sign     = -1,

    -- ---- NAVIGATION steering control law (see navStep). These are the slider-backed
    -- lateral/longitudinal knobs; navStep reads them live. Defaults are first-pass, not
    -- swept. maxWheelAngle sets the feed-forward gain (aim the wheels at the look-ahead
    -- point); the heading PID is an optional trim on the car-heading vs target-heading error.
    -- There is NO cross-track term (pure-pursuit with a tuned look-ahead centers the car).
    maxWheelAngle = 45.0,  -- deg: front-wheel angle at FULL steering input. Feed-forward
                           -- commands full lock when heading error = this. gain = 1/rad.
                           -- Slider reaches 90 deg for race cars that hit full steering lock
                           -- before the wheels reach the mechanical endstop.
    minLookahead  = 5.0,   -- m: floor on look-ahead = max(minLookahead, laK * speed^laA).
    laK           = 2.0,   -- look-ahead coefficient k.
    laA           = 0.8,   -- look-ahead exponent a (1 = linear in speed).
    hdKslip       = 0.2,   -- SIDESLIP feedback gain (session 15e): k_beta on (velocityHeading - carHeading).
                           -- Steers the car back toward its velocity vector = the oversteer correction. It
                           -- REPLACED the redundant heading-P (the feed-forward already provides the
                           -- proportional response via 1/maxWheelAngle). Default 0; raise if the tail pushes wide.
    hdKi          = 0.0,   -- heading-error I (off by default; add for a steady heading offset).
    hdKd          = 0.1,   -- heading-error D (off by default; add to damp heading overshoot).
    -- Heading-PID derivative knobs (session 15d; slider-backed, read live by navStep).
    hdDerivHz     = 100.0, -- corner (Hz) on the derivative low-pass. The yaw-rate damper must PASS
                           -- the weave it damps (~0.5-1 Hz), so raise to ~3-5 Hz for a damper; a low
                           -- value (1 Hz) low-passes the weave away and the D term does nothing. This SAME
                           -- corner also filters the SIDESLIP-RATE derivative (session 15e) - one knob,
                           -- minimum delay; raise toward 100 Hz for an essentially raw (unfiltered) derivative.
    hdMax         = 0.9,   -- clamp on the heading PID term (reference/lock units): a trim band so the
                           -- PID refines but never overrides the feed-forward. Raise if the trim saturates.
    dMode         = 1,     -- D-term source (numeric for the jbeam two-stop switch): 1 = 'meas' yaw-rate
                           -- damper (default, no node-boundary jolt), 0 = 'err' legacy heading-error D.
    slipSpdMin      = 2.0,   -- m/s: SIDESLIP feedback fully OFF at/below this speed. The velocity heading
                           -- atan2(vel.x,vel.y) is degenerate/noisy near standstill, so the oversteer term
                           -- must not act there. Linear ramp from 0 at this speed to full at slipSpdFull.
    slipSpdFull     = 10.0,  -- m/s: SIDESLIP feedback at FULL strength at/above this speed (~36 km/h).
    hdKslipD        = 0.2,   -- SIDESLIP-RATE derivative gain (session 15e): k on d(sideslip)/dt. Adds phase
                           -- LEAD so the oversteer correction anticipates the tail stepping out instead of
                           -- reacting after beta has grown (compensates actuator/tyre/servo delay). Default 0.
                           -- Its derivative is low-passed by the SAME corner as the heading D (cfg.hdDerivHz).
}

-- ---------------------------------------------------------------------------
--  runtime state
-- ---------------------------------------------------------------------------
local S = {
    ready      = false,
    armed      = false,   -- servo active
    ref        = 0,
    refRate    = 0,
    wheel      = 0,       -- FILTERED wheel position (the servo sees this)
    wheelRaw   = 0,       -- raw input.state.steering.val
    wheelF     = 0,       -- filter state
    wheelRate  = 0,
    acc        = 0,       -- fixed-rate servo accumulator
    dtMin      = math.huge,
    dtMax      = -math.huge,
    dtBad      = 0,       -- physics steps rejected by the dt sanity guard
    badDt      = nil,
    force      = 0,       -- wheel force we are asking for (game units, 0..10)
    cancelNow  = 0,       -- the ffbCancel fraction actually applied this step (0 / ffbCancel / ffbCancelIdle)
    integ      = 0,       -- integral term (game force units)
    roadF      = 0,       -- the reaction actually used by the feedforward (see cfg.roadFSrc)
    roadFEst   = 0,       -- the forceAtDriver reconstruction, kept for A/B + diagnostics
    -- PHYSICS TAP state (see the PHYSICS TAP block)
    tapInstalled = nil,   -- true = our hook is the current hydros.testHook
    tapSum     = 0,       -- wheelDispl accumulated since the last fold (2 kHz additions)
    tapN       = 0,       -- samples in the current fold window
    tapDispl   = 0,       -- mean wheelDispl of the last folded window
    tapTerm    = 0,       -- measured road term, game force units
    tapCoef    = 0,       -- wheelFFBForceCoefCurrent at the last fold
    tapKveh    = 1.2,     -- vehicleFFBForceCoef mirror (hydros.lua:44 / :605)
    tapKps     = 1,       -- wheelPowerSteeringCoef mirror (hydros.lua:16)
    tapCalls   = 0,       -- total hook invocations: proof the seam is live
    tapDetach  = 0,       -- times our hook was found replaced
    tapGiveUp  = nil,     -- true = stopped retrying after repeated replacement
    tapBlocked = nil,     -- why the tap is not installed
    coef       = 0,       -- wheelFFBForceCoefCurrent used for the conversion
    tau        = 0,       -- the raw externalForce we hand to hydros (= force / coef)
    tauRaw     = 0,       -- servo output before saturation/slew (force units)
    t          = 0,
    lock       = 510,
    -- generators / transient modes (explicit nil: documents that these are optional)
    gen        = nil,     -- {kind='sine'|'step', ...}
    tauStep    = nil,
    seq        = nil,
    tracking = nil,       -- a square-wave run is in progress
    trackSource = nil,    -- 'menu' (the $ap_pid switch) | 'console' (M.track)
    trackSwitchWas = nil, -- last observed state of the $ap_pid switch, for edge detection
    menuSyncPaused = nil, -- true = slider poll paused (M.menuSync), so console gains win
    tuneAcc    = 0,       -- slider poll accumulator
    sliderChanges = 0,    -- how many times a menu slider moved a gain
    lastSliderChange = nil, -- {var,key,from,to,t} of the most recent one
    blocked    = nil,     -- reason the servo is currently refusing to actuate
    dead       = nil,     -- set by guarded() after any Lua error
    realdt     = nil,     -- last sampled frame time
    -- metrics
    satSteps   = 0,
    steps      = 0,
    peakAbsE   = 0,
    peakAbsTau = 0,
    lastForce  = 0,
    -- recorder
    rec        = false,
    recFile    = nil,
    recNext    = 0,
    recRows    = 0,
}

local clamp = function(v, lo, hi) if v < lo then return lo elseif v > hi then return hi end return v end

-- finite-number guard: Lua floats go NaN/inf silently and then poison filters
local function finite(v, fallback)
    if type(v) ~= 'number' or v ~= v or v == math.huge or v == -math.huge then return fallback end
    return v
end

local function shallowCopy(t)
    local c = {}
    for k, v in pairs(t) do c[k] = v end
    return c
end

-- ---------------------------------------------------------------------------
--  CRITICAL SAFETY RULE (learned the hard way on 0.41)
--  An uncaught Lua error inside a controller's update() propagates out of
--  controller.update() into the vehicle's physics step, and BeamNG tears the whole
--  vehicle down: "Error 0 spawning vehicle", dead inputs, dead FFB. It is NOT
--  recoverable with Ctrl+R; only a level reload clears it.
--  Therefore: every entry point is pcall-guarded, and any error permanently
--  disarms the controller instead of retrying at 2 kHz.
-- ---------------------------------------------------------------------------
local errCount, lastErr = 0, nil

-- `release` is defined in the actuation section further down, but guarded() below calls it
-- in its error path. FORWARD DECLARATION REQUIRED, and it must stay ABOVE guarded(): a
-- local declared later is not in scope yet, so the call would compile as a GLOBAL lookup
-- (_G.release is nil in the vehicle VM) and the crash handler would itself throw
-- "attempt to call global 'release'" from inside guarded() -- which propagates through
-- controller.update() (vehicle_main.lua:78, NOT pcall'd) and tears the vehicle down, the
-- exact failure the guard exists to prevent. Verified both ways in the VM on 0.41.
local release

local function guarded(name, fn)
    return function(...)
        local ok, err = pcall(fn, ...)
        if not ok then
            errCount = errCount + 1
            lastErr = tostring(err)
            if errCount == 1 then
                log('E', 'autopilot', name .. ' threw, controller disarmed and disabled: ' .. lastErr)
            end
            S.dead = true
            S.armed, S.gen, S.tauStep, S.seq = false, nil, nil, nil
            release()
        end
    end
end

-- A missing/typo'd config key is the classic way to throw at 2 kHz. Fail loudly at
-- load time instead, and refuse to arm.
local CFG_REQUIRED = {'kp','kd','kff','ki','intMax','ffbCancel','ffbCancelIdle','roadFMax','roadFSrc','forceMax','headroom',
                      'slewMax','deadband','rateHz','physicsTap','tuneSyncHz','servoHz','posFilterHz','rateLimit','dtMin',
                      'dtMax','realdtMax','cflMin','sign',
                      'pidTrack','trackHz','trackAmp','trackDur'}
local function cfgProblems()
    local bad = {}
    for _, k in ipairs(CFG_REQUIRED) do
        if type(cfg[k]) ~= 'number' or cfg[k] ~= cfg[k] then bad[#bad+1] = k end
    end
    if cfg.servoHz and cfg.servoHz < 1 then bad[#bad+1] = 'servoHz<1' end
    return bad
end

local recordTick  -- defined in the recorder section; called from update() at physics rate

-- ---------------------------------------------------------------------------
--  NATIVE TUNING-MENU SLIDERS (M2c)
-- ---------------------------------------------------------------------------
-- The part jbeam (vehicles/common/autopilot.jbeam) declares a `variables` section, which
-- puts these knobs into the game's per-vehicle TUNING MENU under the category "Autopilot".
-- The engine stores the live value of each one in
--     v.data.variables[<name>] = { val, min, max, step, default, unit, category, title, ... }
-- and a .pc file can set them with "vars": {"$ap_kp": 20}.
--
-- The controller POLLS those records at cfg.tuneSyncHz rather than trusting the
-- spawn-time snapshot handed to init(), for two reasons:
--   1. the sliders take effect while driving, with no respawn;
--   2. it then does not matter whether the engine substituted the "$ap_kp" references in
--      the jbeam's `autopilot` section into numbers or left them as strings (init() only
--      copies numbers, this poll resolves the names either way).
-- lo/hi are the ENGINEERING ranges: a slider can never drive a gain somewhere that makes
-- the servo law unsafe, even if the menu range were wider.
local TUNE_MAP = {
    {var = '$ap_kp',   key = 'kp',          lo = 0.0, hi = 100.0},   -- widened 60->100 for high-speed servo authority
    {var = '$ap_kd',   key = 'kd',          lo = 0.0, hi = 10.0},
    {var = '$ap_ki',   key = 'ki',          lo = 0.0, hi = 100.0},   -- widened 20->100 (headroom; intMax still clamps)
    {var = '$ap_imax', key = 'intMax',      lo = 0.0, hi = 10.0},
    {var = '$ap_ffb',  key = 'ffbCancel',   lo = 0.0, hi = 1.0, scale = 0.01},  -- menu is percent
    {var = '$ap_ffbi', key = 'ffbCancelIdle', lo = 0.0, hi = 1.0, scale = 0.01},  -- menu is percent; servo-OFF road-feel scale
    {var = '$ap_fmax', key = 'forceMax',    lo = 0.0, hi = 10.0},
    {var = '$ap_filt', key = 'posFilterHz', lo = 0.5, hi = 30.0},
    -- Added 2026-12-16: slewMax turned out to be a first-class lever (12 -> 60 was a large
    -- win) but had no slider, so it reverted to the file default on every respawn and the
    -- tuned behaviour could not survive a spawn. Engineering hi is deliberately wider than
    -- the menu's 150; lo = 1 keeps a slider at 0 from freezing the command.
    {var = '$ap_slew', key = 'slewMax',     lo = 1.0, hi = 300.0},
    -- Navigation steering-law knobs (added session 15). Engineering ranges are wider than
    -- the menu display ranges; lo/hi keep a slider from driving the law somewhere unsafe.
    {var = '$ap_maxwa', key = 'maxWheelAngle', lo = 5.0,  hi = 90.0},
    {var = '$ap_minla', key = 'minLookahead',  lo = 2.0,  hi = 40.0},
    {var = '$ap_lak',   key = 'laK',           lo = 0.0,  hi = 5.0},
    {var = '$ap_laa',   key = 'laA',           lo = 0.2,  hi = 2.0},
    {var = '$ap_hdslip',key = 'hdKslip',       lo = 0.0,  hi = 5.0},  -- sideslip feedback (replaced heading-P, redundant)
    {var = '$ap_hdslipd',key = 'hdKslipD',      lo = 0.0,  hi = 5.0},  -- sideslip-RATE derivative (phase lead / delay compensation)
    {var = '$ap_hdki',  key = 'hdKi',          lo = 0.0,  hi = 2.0},
    {var = '$ap_hdkd',  key = 'hdKd',          lo = 0.0,  hi = 5.0},
    -- Heading-PID derivative knobs (session 15d). hdDerivHz/hdMax are ranges; dMode is a two-stop
    -- switch (0 = legacy heading-error D, 1 = yaw-rate damper) because 0.41 has no boolean var type.
    -- hdDerivHz hi 100 = essentially no filter (raw yaw rate) for the damper.
    {var = '$ap_dhz',   key = 'hdDerivHz',     lo = 0.1,  hi = 100.0},
    {var = '$ap_hdmax', key = 'hdMax',         lo = 0.05, hi = 1.0},
    {var = '$ap_dmode', key = 'dMode',         lo = 0,    hi = 1},
}
local SLIDER_BY_KEY = {}
for _, m in ipairs(TUNE_MAP) do SLIDER_BY_KEY[m.key] = m end

local tuneErrLogged = nil

local function varRecord(name)
    local vars = v.data and v.data.variables
    local rec = type(vars) == 'table' and vars[name] or nil
    return type(rec) == 'table' and rec or nil
end

-- ---------------------------------------------------------------------------
--  PID test track: the menu's OFF/ON switch ($ap_pid)
-- ---------------------------------------------------------------------------
-- 0.41 has NO boolean tuning-variable type. Probed live: toggle / bool / boolean /
-- switch / checkbox / onoff rows are all silently dropped (they never appear in
-- v.data.variables), only "range" registers. So the switch is a range pinned to two
-- stops (0..100 with stepDis=100). Anything above 0 counts as ON.
local TRACK_VAR = '$ap_pid'

local function readTrackRecord()
    local rec = varRecord(TRACK_VAR)
    if not rec then return nil end
    if type(rec.val) == 'boolean' then return rec.val and 1 or 0 end
    return finite(rec.val, nil)
end

-- HARD RULE (learned by crashing BeamNG on 2026-12-16): the controller must NEVER write
-- v.data.variables[...].val. Assigning a tuning-variable record commits vehicle config,
-- and a config commit RESPAWNS THE VEHICLE. Doing that from inside the physics step (the
-- square run's auto-stop did exactly this) produced three "Error 0 spawning vehicle
-- 'etk800'" teardowns and then a full crash. The menu records are READ-ONLY to this
-- controller: the menu (and the player) own them, we only poll them.
-- Consequence for the switch below: it is an EDGE TRIGGER. We detect the OFF->ON
-- transition, run for cfg.trackDur seconds, and never write the flag back to clear it.
-- While the switch stays ON the edge is already consumed, so a run cannot restart itself.

-- dur = nil runs until the switch is turned off. source distinguishes a menu-triggered
-- run (the poll may stop it when the switch reads OFF) from a console run (it may not).
local function startTrack(dur, source)
    local a = clamp(finite(cfg.trackAmp, 0.25), 0, 1)
    local f = clamp(finite(cfg.trackHz, 0.2), 0.02, 5)
    local period = 1 / f
    S.seq, S.tauStep = nil, nil          -- open-loop generators must not fight the run
    -- Engage on the half-cycle the wheel is already on, so switching ON never commands
    -- a full lock-to-lock step out of a standstill.
    local phase = (S.wheel >= 0) and 0 or period * 0.5
    S.gen = { kind = 'square', a = a, f = f, center = 0, t0 = S.t - phase, dur = dur }
    S.ref, S.refRate = a * (phase == 0 and 1 or -1), 0
    S.armed, S.tracking, S.blocked, S.trackSource = true, true, nil, source or 'menu'
    log('I', 'autopilot', string.format(
        'PID test track ON (%s): %.2f Hz square +-%.2f norm (+-%.0f deg game wheel, +-%.0f deg at a 900 deg wheel), %s',
        tostring(source or 'menu'), f, a, a * S.lock * 0.5, a * 450,
        (dur and string.format('%.1f s', dur)) or 'runs until OFF'))
end

local function stopTrack()
    if S.gen and S.gen.kind == 'square' then S.gen = nil end
    S.armed, S.refRate, S.tracking, S.trackSource = false, 0, false, nil
    release()
end

local function applyTrackToggle()
    local on = (finite(cfg.pidTrack, 0) > 0)
    if on and not S.trackSwitchWas and not S.tracking then
        -- rising edge only. trackDur = 0 -> nil dur -> the run continues until the switch
        -- is flipped OFF; a positive trackDur bounds it.
        local d = finite(cfg.trackDur, 0)
        startTrack(d > 0 and clamp(d, 0.5, 600) or nil, 'menu')
    elseif not on and S.tracking and S.trackSource == 'menu' then
        -- the player flipped the switch OFF: stop the menu run (a console run is not
        -- governed by the switch -- stop it with disarm() or track(false))
        stopTrack()
    end
    S.trackSwitchWas = on
end

-- VLUA log() output is NOT reachable through the MCP console buffer (verified 0.41), so
-- the slider trail is mirrored into state and exposed by metrics() instead of only logged.
local function syncTuning()
    -- M.menuSync(false) pauses the poll so console gains survive; the menu records stay
    -- untouched either way (see the HARD RULE above).
    if S.menuSyncPaused then return end
    for _, m in ipairs(TUNE_MAP) do
        local rec = varRecord(m.var)
        if rec then
            local x = finite(rec.val, nil)
            if x then
                if m.scale then x = x * m.scale end
                x = clamp(x, m.lo, m.hi)
                if cfg[m.key] ~= x then
                    local old = cfg[m.key]
                    cfg[m.key] = x
                    S.sliderChanges = S.sliderChanges + 1
                    S.lastSliderChange = { var = m.var, key = m.key, from = old, to = x, t = S.t }
                    log('I', 'autopilot', string.format('tuning slider %s: %s -> %s (cfg.%s)',
                        m.var, tostring(old), tostring(x), m.key))
                end
            end
        end
    end
    -- the OFF/ON switch rides along with the gains: cfg.pidTrack is 0/1 regardless of
    -- whether the menu stores 0/1, 0/100 or a boolean
    local t = readTrackRecord()
    if t then
        local flag = (t > 0) and 1 or 0
        if cfg.pidTrack ~= flag then
            cfg.pidTrack = flag
            S.lastSliderChange = { var = TRACK_VAR, key = 'pidTrack', from = nil, to = flag, t = S.t }
        end
    end
    applyTrackToggle()
end

-- A transient nil in a variable record must NOT trip the update() guard and permanently
-- disarm the servo: the sliders are a convenience, the gains are the safety-critical part.
local function syncTuningSafe()
    local ok, err = pcall(syncTuning)
    if not ok and not tuneErrLogged then
        tuneErrLogged = true
        log('W', 'autopilot', 'tuning slider sync failed, gains stay at their current values: ' .. tostring(err))
    end
end

-- Verification helper: what the menu currently holds vs what the servo actually uses.
function M.sliders()
    local out = { present = {}, missing = {} }
    for _, m in ipairs(TUNE_MAP) do
        local rec = varRecord(m.var)
        if rec then
            out.present[m.var] = { menu = rec.val, min = rec.min, max = rec.max, step = rec.step,
                                   default = rec.default, unit = rec.unit,
                                   cfg = cfg[m.key], cfgKey = m.key }
        else
            out.missing[#out.missing+1] = m.var
        end
    end
    out.toggle = { var = TRACK_VAR, menu = readTrackRecord(), cfg = cfg.pidTrack,
                   on = S.tracking or false, source = S.trackSource,
                   amp = cfg.trackAmp, hz = cfg.trackHz, dur = cfg.trackDur,
                   ampDegGame = cfg.trackAmp * S.lock * 0.5 }
    out.menuSyncPaused = S.menuSyncPaused or false
    out.syncHz = cfg.tuneSyncHz
    return out
end

-- ---------------------------------------------------------------------------
--  actuation
-- ---------------------------------------------------------------------------
local function forceCeiling()
    -- the game clamps the driver force to curForceLimit (ramps 0 -> 10 after any
    -- reset, and drops to 0 when the steering is destroyed or the AI takes over)
    local cfl = finite(hydros.curForceLimit, 0)
    return math.min(cfg.forceMax, math.max(0, cfl) * cfg.headroom)
end

local function applyTau(forceCmd, dt)
    -- forceCmd is in GAME FORCE units; convert to externalForce units by dividing
    -- by the speed-dependent coefficient the game multiplies it by.
    local ceiling = forceCeiling()
    forceCmd = clamp(finite(forceCmd, 0), -ceiling, ceiling)
    local maxStep = clamp(cfg.slewMax * dt, 0, math.max(ceiling, 1e-9))
    local d = forceCmd - S.force
    if d >  maxStep then d =  maxStep end
    if d < -maxStep then d = -maxStep end
    S.force = clamp(finite(S.force + d, 0), -ceiling, ceiling)

    local coef = finite(hydros.wheelFFBForceCoefCurrent, 0)
    if coef < 1 then coef = 1 end          -- never divide by a degenerate coefficient
    S.coef = coef
    S.tau = S.force / coef                 -- the raw externalForce we hand over
    hydros.setExternalForce(cfg.sign * S.tau)
end

-- ASSIGNED, not `local function`: `local release` is forward-declared near recordTick so
-- guarded()'s error path can reach it. Writing `local function release()` here would
-- SHADOW that upvalue and leave it nil (verified in the VM: "attempt to call upvalue
-- 'release' (a nil value)"), which is the bug that would take the vehicle down.
release = function()
    -- Clearing the integral here is deliberate: this is the single exit point for every
    -- "we are not actuating" path (unarmed / blocked / bad dt / disarm), so a stale
    -- integral can never survive a disengage and kick the wheel on re-engage.
    S.tauRaw, S.force, S.integ, S.cancelNow = 0, 0, 0, 0
    if S.tau ~= 0 then
        S.tau = 0
        hydros.setExternalForce(0)
    end
end

-- Can we actually move the wheel right now? (FFBcalc gates, measured on 0.41)
-- The stock FFB path is gated by `FFBID >= 0 and playerInfo.anyPlayerSeated`
-- (hydros.lua:212), and the SAME condition gates the wheel -> road passthrough
-- (hydros.lua:304). While it is closed, hydros.forceAtDriver AND
-- input.state.steering.val BOTH freeze at exactly 0 even though curForceLimit,
-- coefCurrent and realdt all look healthy. That is precisely the §5.4 "dead seam"
-- log signature, and it is why outcome-based watchdogs are unreliable (a static
-- equilibrium hold looks identical) -- read the gate directly instead.
-- FFBID is a local in hydros.lua, exposed as hydros.getFFBID() (hydros.lua:787); it is
-- set to -1 during a respawn (hydros.lua:517/592) and re-registered afterwards (:529).
local function ffbGateReason()
    if type(playerInfo) == 'table' and not playerInfo.anyPlayerSeated then
        return 'no seated player (playerInfo.anyPlayerSeated=false): the game disables FFB output AND the wheel->road passthrough'
    end
    if type(hydros.getFFBID) == 'function' then
        local id = finite(select(2, pcall(hydros.getFFBID)), -1)
        if id < 0 then
            return string.format('hydros FFBID = %d: no FFB device registered (it is -1 during/after a respawn until the wheel driver re-registers)', id)
        end
    end
    return nil
end

local function actuable()
    if S.dead then return false, 'controller disabled after a Lua error: ' .. tostring(lastErr) end
    if #cfgProblems() > 0 then return false, 'invalid config: ' .. table.concat(cfgProblems(), ', ') end
    if type(hydros) ~= 'table' or type(hydros.setExternalForce) ~= 'function' then return false, 'no hydros.setExternalForce' end
    if not hydros.enableFFB then return false, 'hydros.enableFFB is off' end
    local gate = ffbGateReason()
    if gate then return false, gate end
    local cfl = finite(hydros.curForceLimit, 0)
    if cfl < cfg.cflMin then
        return false, string.format('curForceLimit = %.2f (FFB authority ramping or killed by a frame stall)', cfl)
    end
    local rd = finite(select(2, pcall(function() return obj:getRealdt() end)), 0)
    if rd > cfg.realdtMax then
        return false, string.format('frame time %.3f s > %.2f s: window unfocused/minimized, game kills FFB authority', rd, cfg.realdtMax)
    end
    if type(input) ~= 'table' or type(input.state) ~= 'table' or type(input.state.steering) ~= 'table' then
        return false, 'no input.state.steering'
    end
    return true, 'ok'
end

-- ---------------------------------------------------------------------------
--  PHYSICS TAP (hydros.testHook) -- direct read-only view of the road term
-- ---------------------------------------------------------------------------
-- roadFF() below can only ESTIMATE the car's reaction, because the road term of
-- hydros.lua:213 is not readable: wheelDispl is a local argument of FFBcalc (:211),
-- vehicleFFBForceCoef is a file-local (:44), and shDif exists only at :461. But
-- hydros.lua:464-465 calls an optional public seam just before FFBcalc:
--     runFFBCalc, hydroPos = M.testHook(dtSim, simWheelPos, hydroPos / max(1, FFBhcount))
-- simWheelPos is already divided at :462 and shDif is formed at :461, so
--     arg2 - arg3 == shDif / max(1, FFBhcount) == the EXACT wheelDispl passed to FFBcalc
-- at :470. That is the quantity the road term is built from, so the tap measures
--     P = coefCurrent * kveh * wheelDispl * kps
-- directly, instead of reconstructing it from forceAtDriver -- which also carries the
-- game's own damping force (:253), softlock (:267-269) and G-force term (:223). That
-- contamination is exactly what made roadF unusable for splitting column friction from
-- game damping (measured residual: mean 0.50, p90 0.65, max 2.11 force units).
--
-- CONTRACT / SAFETY. This runs inside hydros.update at the 2 kHz physics rate and is
-- NOT pcall'd by the game, so an error here tears the vehicle down like any other
-- uncaught error in the physics step. Therefore:
--   * MUST return a truthy first value. A nil/false first return sets runFFBCalc=false
--     and SKIPS FFBcalc, i.e. silently kills all FFB and all our authority.
--   * The second return value is assigned to hydroPos, a per-frame local declared at
--     :426 that is NEVER READ after :465 (shDif was already formed at :461, and FFBcalc
--     at :470 does not take hydroPos). Verified in source: the value is dead, so handing
--     it back verbatim is a guaranteed no-op. Do NOT turn this into a write.
--   * Type-guarded, allocation-free, no reachable error path. tapN is capped so an
--     orphaned hook (controller gone, hydros still holding it) cannot accumulate forever.
--   * We refuse to install over a foreign hook rather than chain through it silently:
--     a foreign hook may legitimately return false or rewrite hydroPos.
local function tapHook(dtSim, simWheelPos, hydroPosAvg)
    if type(simWheelPos) == 'number' and type(hydroPosAvg) == 'number' then
        local d = simWheelPos - hydroPosAvg
        -- both comparisons are false for NaN; inf is rejected by the magnitude test
        if d > -1e30 and d < 1e30 and S.tapN < 65536 then
            S.tapSum = S.tapSum + d
            S.tapN = S.tapN + 1
        end
    end
    return true, hydroPosAvg
end

-- vehicleFFBForceCoef is a file-local in hydros.lua; mirror its own assignment rule
-- (:604-605): if v.data.input and v.data.input.FFBcoef ~= nil then it is FFBcoef * 1.2,
-- otherwise the :44 default of 1.2 stays.
local function tapKveh()
    local c = v.data and v.data.input and v.data.input.FFBcoef
    if type(c) == 'number' and c == c then return c * 1.2 end
    return 1.2
end

local function tapInstall()
    if S.tapInstalled then return true end
    if type(hydros) ~= 'table' then return false, 'no hydros module yet' end
    if hydros.testHook ~= nil and hydros.testHook ~= tapHook then
        return false, 'a foreign hydros.testHook is installed; refusing to overwrite it'
    end
    hydros.testHook = tapHook
    S.tapInstalled = true
    return true
end

local function tapUninstall()
    if S.tapInstalled and type(hydros) == 'table' and hydros.testHook == tapHook then
        hydros.testHook = nil
    end
    S.tapInstalled = nil
    S.tapSum, S.tapN = 0, 0
end

-- Close the 2 kHz tap window into one sample. wheelDispl is a hydro deflection and is
-- noisy at the physics rate, so the window MEAN is the right statistic; P is then formed
-- with the same three constants hydros.lua:213 uses.
local function tapFold()
    if S.tapN > 0 then
        S.tapDispl = S.tapSum / S.tapN
        S.tapCalls = S.tapCalls + S.tapN
    else
        S.tapDispl = 0
    end
    S.tapSum, S.tapN = 0, 0
    if type(hydros) ~= 'table' then
        S.tapTerm = 0
        return
    end
    S.tapCoef = finite(hydros.wheelFFBForceCoefCurrent, 0)
    S.tapKps  = finite(hydros.wheelPowerSteeringCoef, 1)
    S.tapKveh = tapKveh()
    S.tapTerm = S.tapCoef * S.tapKveh * S.tapDispl * S.tapKps
end

-- Reinstall / self-heal at the slider-poll rate (cfg.tuneSyncHz, 5 Hz). A vehicle swap or
-- respawn re-requires hydros, which hands out a FRESH module table with testHook = nil,
-- so the seam has to be re-attached. If something keeps stealing it we stop after a few
-- attempts rather than getting into a fight over the seam.
local function tapMaintain()
    if cfg.physicsTap == 0 then
        if S.tapInstalled then tapUninstall() end
        S.tapBlocked = 'physicsTap = 0: tap disabled'
        return
    end
    if S.tapGiveUp then return end
    if S.tapInstalled then
        if type(hydros) ~= 'table' or hydros.testHook ~= tapHook then
            S.tapInstalled = nil
            S.tapDetach = S.tapDetach + 1
            if S.tapDetach >= 3 then
                S.tapGiveUp = true
                S.tapBlocked = 'hydros.testHook kept being replaced by another mod; tap gave up'
                log('W', 'autopilot', S.tapBlocked)
            else
                S.tapBlocked = 'hydros.testHook was replaced; re-installing'
            end
        end
        return
    end
    local ok, why = tapInstall()
    S.tapBlocked = ok and nil or why
end

-- ---------------------------------------------------------------------------
--  physics-rate servo
-- ---------------------------------------------------------------------------
-- Reconstruct the CAR's own steering reaction, in game force units, and return the
-- force command that cancels `cfg.ffbCancel` of it.
-- hydros.lua:213 computes  forceAtWheel = coefCurrent*(kveh*wheelDispl*kps + extApplied)
-- and our own contribution to that number is exactly cfg.sign*S.force, because
-- applyTau() hands over extApplied = cfg.sign*S.force/coefCurrent. Subtracting it
-- leaves the car's reaction: caster self-centring, tyre scrub and steering-column
-- friction, i.e. everything the vehicle itself puts into the loop. Cancelling it means
-- making our contribution equal -roadF, and our contribution is cfg.sign*force, so the
-- force we must ask for is -roadF/cfg.sign.
-- NOTE: this is an ESTIMATE, not a measurement. forceAtDriver is refreshed only inside the
-- 200 Hz driver-send block (:227 -> :277), it is post-smoother / post-damping /
-- post-softlock / post-compression / post-clamp, and S.force here is the PREVIOUS servo
-- step. Compare it against the tap (metrics().tapTerm) to see the error. Cancelling with
-- ffbCancel=1 is exact only for a CONSTANT road term: substituting roadF(k) into
-- cmd = PID + a*roadF gives forceAtDriver(k+1) = dP + P(k+1) - a*P(k), so the residual
-- disturbance is the per-step change dP -- worst at the square-wave edges.
-- This is also the measurement that separates the two frictions we care about: roadF is
-- the ETK's share, and whatever break-away torque is left with ffbCancel=1 is the
-- steering wheel hardware's own share.
local function roadFF(ffb)
    -- ffb = the fraction of the reaction to null out. Defaults to the ARMED gain
    -- (cfg.ffbCancel); servoStep passes cfg.ffbCancelIdle for the disarmed "power
    -- steering" path, so the two are independent (see the idle branch in servoStep).
    if ffb == nil then ffb = cfg.ffbCancel end
    S.cancelNow = ffb
    -- (a) the reconstruction, always computed so the A/B diagnostic survives whichever
    -- source is selected. NOTE: with an FFB response-correction curve loaded
    -- (hydros.lua:235 -> getDriverForce) forceAtDriver is a PRE-DISTORTED driver number,
    -- not the summing-junction force, so this subtraction is no longer an identity.
    local rf = finite(hydros.forceAtDriver, nil)
    S.roadFEst = rf and (rf - cfg.sign * S.force) or 0
    -- (b) the tap value: the physics term itself, read at the summing junction.
    local tapOK = cfg.roadFSrc ~= 0 and S.tapInstalled and S.tapCalls > 0
    local src = tapOK and S.tapTerm or S.roadFEst
    S.roadF = clamp(src, -cfg.roadFMax, cfg.roadFMax)
    return -S.roadF / cfg.sign * ffb
end

-- ---------------------------------------------------------------------------
--  servo step, run at cfg.servoHz (decoupled from the physics rate on purpose:
--  the FFB output to the wheel driver is throttled to 200 Hz wall clock, so
--  running the derivative path faster than that only adds aliasing)
-- ---------------------------------------------------------------------------

-- Forward declarations for navigation (defined at end of file)
local nav
local navStep
local deferredBakeIfNeeded   -- defined near the route-bake helpers; used by updateImpl's 1 Hz poll

local function servoStep(dt)
    local w = S.wheel
    -- frame time, sampled at the servo rate (2 kHz here would be pure waste)
    S.realdt = obj.getRealdt and finite(obj:getRealdt(), nil) or nil
    -- reference generator
    if S.gen then
        local g = S.gen
        local u = S.t - g.t0
        if g.dur and u > g.dur then
            S.gen = nil
            S.refRate = 0
            if g.kind == 'square' then
                -- A test run must end in passthrough, not in a held reference: otherwise
                -- the wheel is pinned at the last square level until someone disarms.
                -- NO write to the menu record here (that physics-rate record write is what
                -- crashed the game); the switch edge is already consumed, so the run cannot
                -- restart while the switch stays ON.
                S.armed, S.tracking, S.trackSource = false, false, nil
                release()
            end
        elseif g.kind == 'sine' then
            local w2 = 2 * math.pi * g.f
            S.ref     = g.center + g.a * math.sin(w2 * u)
            S.refRate = g.a * w2 * math.cos(w2 * u)
        elseif g.kind == 'square' then
            -- PID test track: 50% duty square wave about center = 0. refRate is 0 on the
            -- flats; the step edges are carried by the P term, and Kd sees -wheelRate
            -- (pure damping) because the reference has no rate.
            local period = 1 / g.f
            local ph = u % period
            S.ref     = g.center + g.a * (ph < period * 0.5 and 1 or -1)
            S.refRate = 0
        else -- step
            S.ref     = g.value
            S.refRate = 0
        end
    end

    if S.seq then
        -- An open-loop run against a closed FFB gate measures nothing; §5.4 was exactly
        -- this, logged as a healthy-looking run. Refuse and say why instead.
        local gate = ffbGateReason()
        if gate then
            S.blocked = gate
            release()
            return
        end
        local u = S.t - S.seq.t0
        if u > S.seq.total then
            S.seq = nil
            release()
        else
            for _, r in ipairs(S.seq.rows) do
                if u >= r.t0 and u < r.t0 + r.dur then
                    -- open-loop force, plus the road-cancellation term so that the
                    -- staircase measures the plant that is LEFT after the vehicle's own
                    -- reaction is nulled (ffbCancel=0 keeps it purely open loop)
                    local cmd = r.value + roadFF()
                    S.tauRaw = cmd
                    applyTau(cmd, dt)
                    break
                end
            end
        end
        _G.autopilotDbg = { t = S.t, wheel = S.wheel, wheelRate = S.wheelRate, tau = S.tau,
                            force = hydros.forceAtDriver, mode = 'seq' }
        return
    end

    -- open-loop torque step: the clean primitive for identifying the wheel plant
    if S.tauStep then
        local gate = ffbGateReason()
        if gate then
            S.blocked = gate
            release()
            return
        end
        local u = S.t - S.tauStep.t0
        if u > S.tauStep.dur then
            S.tauStep = nil
            release()
        else
            local cmd = S.tauStep.value + roadFF()
            S.tauRaw = cmd
            applyTau(cmd, dt)
        end
        _G.autopilotDbg = { t = S.t, wheel = S.wheel, wheelRate = S.wheelRate, tau = S.tau,
                            force = hydros.forceAtDriver, mode = 'tauStep' }
        return
    end

    if not S.armed then
        -- bumpless: track the driver
        if not S.gen then S.ref = w end
        S.refRate = 0
        -- Idle road-feel cancellation ("power steering"): with the autopilot servo
        -- DISARMED we can still feed the car's own steering reaction back through the FFB
        -- path, at a SEPARATE fraction cfg.ffbCancelIdle (menu $ap_ffbi), so the player
        -- scales manual road feel independently of the autopilot's tuned ffbCancel. Pure
        -- feedforward from the measured tap term: NO PID, NO integral, so no windup, and
        -- we only ever ADD a force equal to -fraction*roadF (never a position hold), so
        -- the driver keeps full authority. Gated by actuable() exactly like the armed
        -- path, so a closed FFB gate or a frame stall releases instead of leaving a stale
        -- force. See the cfg.ffbCancelIdle comment for the 0/1 meaning and caveats.
        if cfg.ffbCancelIdle > 0 then
            local ok, why = actuable()
            if ok then
                S.blocked = nil
                local ff = roadFF(cfg.ffbCancelIdle)
                S.tauRaw = ff
                applyTau(ff, dt)
                return
            else
                S.blocked = why
            end
        end
        release()
        return
    end

    local ok, why = actuable()
    if not ok then
        S.blocked = why
        release()
        return
    end
    S.blocked = nil

    -- Navigation: update S.ref from heading error before the PID step. If navStep
    -- disengages (arrived / route lost) it disarms and we stop without torque.
    if nav.active then
        if not navStep(dt) then return end
    end

    local e  = S.ref - w
    local ed = S.refRate - S.wheelRate
    if math.abs(e) < cfg.deadband then e = 0 end

    local ff = roadFF()
    local raw = cfg.kp * e + cfg.kd * ed + cfg.kff * S.refRate + S.integ + ff
    S.tauRaw = raw
    local ceiling = forceCeiling()
    local cmd = clamp(raw, -ceiling, ceiling)
    local saturated = raw ~= cmd
    if saturated then S.satSteps = S.satSteps + 1 end

    -- Conditional anti-windup: freeze the integral while the actuator is saturated
    -- (exactly when it would otherwise accumulate against stiction), and clamp anyway.
    -- dt here is the servo sub-step, not the physics dt.
    if cfg.ki > 0 and not saturated then
        S.integ = clamp(S.integ + cfg.ki * e * dt, -cfg.intMax, cfg.intMax)
    end

    S.steps = S.steps + 1
    if math.abs(e) > S.peakAbsE then S.peakAbsE = math.abs(e) end
    if math.abs(cmd) > S.peakAbsTau then S.peakAbsTau = math.abs(cmd) end

    applyTau(cmd, dt)
end

local function updateImpl(dt)
    if not S.ready or S.dead then return end

    -- dt sanity: around pause / reset / hitching frames the engine can hand us a
    -- pathological dt. Every filter and the slew limiter assume a sane one.
    if type(dt) == 'number' and dt == dt then
        if dt < S.dtMin then S.dtMin = dt end
        if dt > S.dtMax then S.dtMax = dt end
    end
    if type(dt) ~= 'number' or dt ~= dt or dt < cfg.dtMin or dt > cfg.dtMax then
        S.dtBad, S.badDt = S.dtBad + 1, dt
        release()
        return
    end
    S.t = S.t + dt

    -- native tuning-menu sliders: pick up player edits without a respawn
    local tshz = finite(cfg.tuneSyncHz, 0)
    if tshz >= 1 then
        S.tuneAcc = S.tuneAcc + dt
        if S.tuneAcc >= 1 / tshz then
            S.tuneAcc = 0
            syncTuningSafe()
            tapMaintain()
        end
    end

    -- Navigation route poll: the GE extension's own update() is not reliably
    -- dispatched for a mod loaded mid-session, so the vehicle's proven 2 kHz loop
    -- drives it. Once per second, ask the GE to push the current navigation route
    -- if it changed (new destination set in-game). The GE side queues setRoute back.
    S.navAcc = (S.navAcc or 0) + dt
    if S.navAcc >= 1.0 then
        S.navAcc = 0
        -- The GE extension is NOT guaranteed to be loaded (it is not always
        -- auto-discovered at world init, and a mid-session load is not added to the
        -- update dispatch list -- HANDOVER 0.28). The pcall on THIS side only guards
        -- the queueGameEngineLua call itself; it cannot guard the error raised LATER
        -- when the queued string runs in the GE VM. So the guard must live INSIDE the
        -- queued chunk: self-heal by loading the extension if it is missing, then call
        -- it only if it exists. Without this, a missing autopilotNav threw a FATAL LUA
        -- ERROR once per second ("attempt to index global 'autopilotNav' (a nil value)").
        pcall(function()
            obj:queueGameEngineLua(
                'if not autopilotNav then pcall(function() extensions.load("autopilotNav") end) end; '
                .. 'if autopilotNav and autopilotNav.requestRoute then autopilotNav.requestRoute() end')
        end)
        -- If the graph loaded after engage, bake the route now (see deferredBakeIfNeeded).
        deferredBakeIfNeeded()
    end

    -- filter the POSITION first, then differentiate it. Differentiating the raw
    -- value amplifies its quantization noise (this is what blew up the D term).
    -- Defensive read: this runs at 2 kHz, and a throw here would trip the guard and
    -- permanently disarm the controller for a merely transient nil.
    local st = input.state and input.state.steering
    local raw = st and finite(st.val, S.wheelRaw) or S.wheelRaw
    local a   = 1 - math.exp(-dt * 2 * math.pi * cfg.posFilterHz)
    S.wheelF  = S.wheelF + (raw - S.wheelF) * a
    S.wheelRate = clamp(finite((S.wheelF - S.wheel) / dt, S.wheelRate),
                        -cfg.rateLimit, cfg.rateLimit)
    S.wheelRaw, S.wheel = raw, S.wheelF
    recordTick()

    S.acc = S.acc + dt
    if S.acc < 1 / cfg.servoHz then return end
    -- close the 2 kHz physics-tap window at the SERVO rate: each CSV row then carries the
    -- mean wheelDispl of the last servo period (<=10 ms), while the neighbouring columns
    -- are instantaneous samples. Folding at the physics rate would defeat the averaging.
    tapFold()
    local sdt = S.acc
    S.acc = 0
    servoStep(sdt)
end

M.update = guarded('update', updateImpl)

-- ---------------------------------------------------------------------------
--  recorder (system identification / tuning evidence)
-- ---------------------------------------------------------------------------
local function recOpen()
    local path = 'mods/unpacked/autopilot_probe/ref/autopilot_log.csv'
    local f = io.open(path, 'w')
    if not f then return nil, path end
    f:write('t,ref,wheel,wheelRate,err,cmdRaw,forceCmd,forceExt,forceAtDriver,curForceLimit,coefCurrent,airspeed,armed,roadF,estF,integ,realdt,blocked,displ,physF,tapN,cancelNow\n')
    S.recFile, S.recRows, S.recNext = f, 0, S.t
    return path
end

recordTick = function()
    if not S.rec or not S.recFile then return end
    if S.t < S.recNext then return end
    S.recNext = S.t + 1 / cfg.rateHz
    S.recRows = S.recRows + 1
    S.lastForce = hydros.forceAtDriver or 0
    -- realdt + blocked are logged because the game's OWN gate (hydros.debugDraw ->
    -- resetFFBSmoother whenever getRealdt() > 1/10, i.e. window unfocused/minimized)
    -- silently removes all torque authority, and a test run without these columns is
    -- indistinguishable from a dead actuation seam.
    -- displ/physF are servo-period MEANS (see tapFold); roadF is the estimate of the same
    -- quantity, so (roadF - physF) is the reconstruction error, and physF is the clean
    -- feed for the ffbCancel / friction work.
    S.recFile:write(string.format('%.4f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.5f,%.4f,%.3f,%.2f,%.2f,%d,%.4f,%.5f,%.5f,%.4f,%d,%.6f,%.4f,%d,%.2f\n',
        S.t, S.ref, S.wheel, S.wheelRate, S.ref - S.wheel, S.tauRaw, S.force, S.tau,
        S.lastForce, hydros.curForceLimit or 0, hydros.wheelFFBForceCoefCurrent or 0,
        electrics.values.airspeed or 0, S.armed and 1 or 0, S.roadF, S.roadFEst, S.integ,
        S.realdt or 0, S.blocked and 1 or 0,
        S.tapDispl, S.tapTerm, S.tapN, S.cancelNow))
end

-- ---------------------------------------------------------------------------
--  console API
-- ---------------------------------------------------------------------------
-- Open-loop torque step: the clean primitive for identifying the wheel plant
-- (stiction break-away torque, torque -> steady rate). value is in servo
-- convention (positive = push the wheel toward positive steering).
function M.tauStep(value, dur)
    S.armed = false
    S.gen = nil
    release()
    S.tauStep = { value = value or 0.1, dur = dur or 2, t0 = S.t }
    return 'tauStep ' .. tostring(value or 0.1) .. ' for ' .. tostring(dur or 2) .. 's'
end

function M.seq(steps, hold, gap)
    -- steps: {v1,v2,...}; each held for `hold` s, separated by `gap` s of zero torque
    local seq, t = {}, 0
    for _, v in ipairs(steps or {}) do
        seq[#seq+1] = { t0 = t,          dur = hold, value = v }
        t = t + hold
        seq[#seq+1] = { t0 = t,          dur = gap,  value = 0 }
        t = t + gap
    end
    S.armed = false
    S.gen = nil
    release()
    S.seq = { rows = seq, t0 = S.t, total = t }
    return 'seq n=' .. #seq .. ' total=' .. t .. 's'
end

function M.wiggle(a, f, dur)
    S.armed = true
    S.gen = { kind = 'sine', a = a or 0.08, f = f or 0.5, dur = dur or 8,
              center = S.wheel, t0 = S.t }
    return 'sine amp='..tostring(a or 0.08)..' f='..tostring(f or 0.5)..'Hz dur='..tostring(dur or 8)..'s'
end

function M.step(value, dur)
    S.armed = true
    S.gen = { kind = 'step', value = value or 0.15, dur = dur, t0 = S.t }
    return 'step -> '..tostring(value or 0.15)
end

function M.hold(value)
    S.gen = nil
    S.armed = true
    S.ref, S.refRate = value or S.wheel, 0
    return 'hold '..tostring(S.ref)
end

function M.disarm()
    -- Stops the run without touching the menu record (records are read-only here). The
    -- switch edge stays consumed, so a still-ON switch does not re-arm the sweep; the
    -- player must flip it OFF then ON for another run.
    S.armed, S.gen, S.refRate = false, nil, 0
    S.tauStep, S.seq = nil, nil
    S.tracking = false
    release()
    return 'disarmed'
end

-- PID test track: the console twin of the menu's OFF/ON switch. on=true|false;
-- amp/hz override cfg.trackAmp / cfg.trackHz for this run; dur bounds the run
-- (nil = indefinite -- and a console run is NOT stopped by the menu switch, so stop it
-- with disarm() or track(false)). Does NOT write the menu record.
function M.track(on, amp, hz, dur)
    if amp ~= nil then cfg.trackAmp = clamp(finite(amp, cfg.trackAmp), 0, 1) end
    if hz  ~= nil then cfg.trackHz  = clamp(finite(hz,  cfg.trackHz), 0.02, 5) end
    local want = (on == nil) and true or (on and true or false)
    S.tracking = false                 -- force a (re)start so amp/hz/dur take effect
    if want then startTrack(dur, 'console') else stopTrack() end
    return { tracking = S.tracking or false, source = S.trackSource,
             amp = cfg.trackAmp, hz = cfg.trackHz,
             ampDegGame = cfg.trackAmp * S.lock * 0.5, dur = dur,
             menuSwitch = readTrackRecord() }
end

-- Pause/resume the slider poll. While paused, tune() values survive instead of being
-- re-pulled from the menu records at cfg.tuneSyncHz. Resuming re-pulls immediately.
-- This is the safe way to drive gain sweeps from the console: the menu is never written.
function M.menuSync(on)
    S.menuSyncPaused = not (on == nil or on and true or false)
    if not S.menuSyncPaused then syncTuning() end
    return { menuSyncPaused = S.menuSyncPaused or false, cfg = shallowCopy(cfg) }
end

-- gains are in GAME FORCE units: kp [force per normalized lock unit],
-- kd [force per normalized lock unit per s]. forceMax is the force ceiling.
-- ki [force per normalized lock unit per s], intMax [force], ffbCancel [0..1].
function M.tune(kp, kd, kff, forceMax, slewMax, ki, intMax, ffbCancel, ffbCancelIdle)
    local proposed = { kp = kp, kd = kd, kff = kff, forceMax = forceMax, slewMax = slewMax,
                       ki = ki, intMax = intMax, ffbCancel = ffbCancel, ffbCancelIdle = ffbCancelIdle }
    for k, v in pairs(proposed) do
        if v ~= nil then
            if type(v) ~= 'number' or v ~= v then
                return { error = 'rejected non-numeric ' .. k .. ' = ' .. tostring(v), cfg = shallowCopy(cfg) }
            end
            cfg[k] = v
        end
    end
    cfg.ffbCancel = clamp(cfg.ffbCancel, 0, 1)   -- it is a fraction; keep it honest
    cfg.ffbCancelIdle = clamp(cfg.ffbCancelIdle, 0, 1)
    -- tune() edits the LIVE cfg only. It deliberately does NOT write the tuning-menu
    -- records: writing a record commits vehicle config and can respawn the vehicle (that
    -- is what crashed BeamNG on 2026-12-16). So a slider-backed key set here is transient
    -- -- the poll re-pulls the menu value at cfg.tuneSyncHz unless the poll is paused with
    -- M.menuSync(false). sliderOwned + menuSyncPaused below make that explicit.
    local sliderOwned, sliderClamp = {}, nil
    for k, val in pairs(proposed) do
        local m = val ~= nil and SLIDER_BY_KEY[k] or nil
        if m then
            sliderOwned[#sliderOwned+1] = k
            -- report a value the menu slider could not express, so the operator knows it
            -- will be pulled back to the slider range on the next sync tick
            if val < m.lo or val > m.hi then
                sliderClamp = sliderClamp or {}
                sliderClamp[k] = clamp(val, m.lo, m.hi)
            end
        end
    end
    if not S.menuSyncPaused then syncTuning() end   -- menu wins unless the poll is paused
    local out = shallowCopy(cfg)   -- COPY, so callers cannot corrupt the live table
    out.sliderOwned    = sliderOwned
    out.menuSyncPaused = S.menuSyncPaused or false
    if sliderClamp  then out.sliderClamp = sliderClamp end
    return out
end

function M.metrics()
    return {
        armed = S.armed, ready = S.ready, blocked = S.blocked,
        ref = S.ref, refRate = S.refRate,
        wheel = S.wheel, wheelRate = S.wheelRate,
        err = S.ref - S.wheel,
        forceCmd = S.force, forceExt = S.tau, cmdRaw = S.tauRaw,
        integ = S.integ, roadF = S.roadF, roadFEst = S.roadFEst, roadFSrc = cfg.roadFSrc,
        ffbCancel = cfg.ffbCancel, ffbCancelIdle = cfg.ffbCancelIdle, cancelNow = S.cancelNow,
        -- PHYSICS TAP. tapTerm is the road term MEASURED at the summing junction;
        -- roadFEst is the reconstruction of the same quantity from forceAtDriver, and
        -- roadF is whichever one the feedforward actually used (cfg.roadFSrc).
        tapInstalled = S.tapInstalled or false, tapCalls = S.tapCalls,
        tapDispl = S.tapDispl, tapTerm = S.tapTerm, tapCoef = S.tapCoef,
        tapKveh = S.tapKveh, tapKps = S.tapKps,
        tapBlocked = S.tapBlocked, tapDetach = S.tapDetach, tapGiveUp = S.tapGiveUp or false,
        roadFminusTap = S.roadFEst - S.tapTerm,
        realdt = S.realdt,
        dead = S.dead, errors = errCount, lastError = lastErr,
        cfgProblems = cfgProblems(),
        coefCurrent = S.coef, ceiling = forceCeiling(),
        dtMin = S.dtMin, dtMax = S.dtMax, dtBad = S.dtBad, badDt = S.badDt,
        wheelRaw = S.wheelRaw,
        tracking = S.tracking or false, trackSource = S.trackSource,
        menuSyncPaused = S.menuSyncPaused or false,
        seated = (type(playerInfo) == 'table') and playerInfo.anyPlayerSeated or nil,
        ffbID = (type(hydros.getFFBID) == 'function') and select(2, pcall(hydros.getFFBID)) or nil,
        trackDur = cfg.trackDur,
        airspeed = finite(electrics and electrics.values and electrics.values.airspeed, nil),
        sliderChanges = S.sliderChanges, lastSliderChange = S.lastSliderChange,
        forceAtDriver = hydros.forceAtDriver,
        curForceLimit = hydros.curForceLimit,
        coefCurrent   = hydros.wheelFFBForceCoefCurrent,
        lock          = S.lock,
        cfg           = shallowCopy(cfg),   -- COPY: handing out the live table lets a
                                            -- caller corrupt the running controller
        steps = S.steps, satSteps = S.satSteps,
        peakAbsE = S.peakAbsE, peakAbsTau = S.peakAbsTau,
        simTime = S.t,
    }
end

function M.resetMetrics()
    S.satSteps, S.steps, S.peakAbsE, S.peakAbsTau = 0, 0, 0, 0
    S.dtMin, S.dtMax, S.dtBad, S.badDt = math.huge, -math.huge, 0, nil
end

function M.record(on)
    if on then
        if S.recFile then S.recFile:close() end
        local path, why = recOpen()
        S.rec = path ~= nil
        return path or ('cannot open ' .. tostring(why))
    else
        if S.recFile then S.recFile:close(); S.recFile = nil end
        S.rec = false
        return 'stopped, rows=' .. S.recRows
    end
end

-- PHYSICS TAP control (see the PHYSICS TAP block). Read-only instrumentation: switching
-- it off only removes our hook from hydros.testHook, it cannot change a force. An
-- explicit tap(true) also clears the give-up latch after a foreign-hook fight.
function M.tap(on)
    if on == nil then on = true end
    cfg.physicsTap = (on and true or false) and 1 or 0
    if cfg.physicsTap == 0 then
        tapUninstall()
        S.tapBlocked = 'physicsTap = 0: tap disabled'
    else
        S.tapGiveUp, S.tapDetach = nil, 0
        local ok, why = tapInstall()
        S.tapBlocked = ok and nil or why
    end
    return { installed = S.tapInstalled or false, blocked = S.tapBlocked,
             calls = S.tapCalls, detach = S.tapDetach, giveUp = S.tapGiveUp or false,
             displ = S.tapDispl, physF = S.tapTerm,
             coef = S.tapCoef, kveh = S.tapKveh, kps = S.tapKps }
end

-- ---------------------------------------------------------------------------
--  controller lifecycle
-- ---------------------------------------------------------------------------
function M.init(data)
    if type(data) == 'table' then
        local unresolved = {}
        for k, val in pairs(data) do
            if cfg[k] ~= nil and type(val) == 'number' then
                cfg[k] = val
            elseif cfg[k] ~= nil and type(val) == 'string' and val:sub(1, 1) == '$' then
                -- the engine left the jbeam `autopilot` section as variable references
                -- instead of resolving them; the slider poll handles that case, so this
                -- is informational only (and tells us which mechanism 0.41 actually uses)
                unresolved[#unresolved+1] = k .. '=' .. val
            end
        end
        if #unresolved > 0 then
            log('I', 'autopilot', 'jbeam gain references not resolved by the engine, slider sync will apply them: ' .. table.concat(unresolved, ' '))
        end
    end
    S.lock = (v.data.input and v.data.input.steeringWheelLock) or 510
    S.dead = false
    local bad = cfgProblems()
    if #bad > 0 then
        log('E', 'autopilot', 'REFUSING TO ARM - invalid config keys: ' .. table.concat(bad, ', '))
    end
    S.ready = true
    S.t = 0
    S.tuneAcc = 0
    S.menuSyncPaused = nil      -- a fresh spawn: the menu is the source of truth again
    -- The switch edge is NOT pinned here. Dragging the switch ON commits vehicle config,
    -- which respawns the car, so the ON state normally arrives through this init() -- the
    -- first poll sees a rising edge and starts the run. That is the behaviour verified
    -- from the menu on 2026-12-15. A run is still one-shot: after the first observation
    -- S.trackSwitchWas is true, so a still-ON switch cannot restart the sweep forever.
    S.tracking, S.trackSource, S.trackSwitchWas = false, nil, nil
    -- a fresh vehicle means a fresh hydros module table: our hook went away with the old
    -- one, so forget ownership and let tapMaintain re-attach the seam on the new module.
    S.tapInstalled, S.tapBlocked, S.tapGiveUp = nil, nil, nil
    S.tapSum, S.tapN, S.tapCalls, S.tapDetach = 0, 0, 0, 0
    S.tapDispl, S.tapTerm = 0, 0
    tuneErrLogged = nil
    syncTuningSafe()      -- adopt the menu values at spawn, before the first servo step
    _G.autopilotCtl = M   -- dev handle for the Lua console / MCP
    log('I', 'autopilot', string.format('controller loaded: lock=%d deg, kp=%s kd=%s forceMax=%s sign=%s servoHz=%s',
        S.lock, tostring(cfg.kp), tostring(cfg.kd), tostring(cfg.forceMax), tostring(cfg.sign), tostring(cfg.servoHz)))
end

local function resetImpl()
    -- no destroy hook: this is where the CSV handle must be released
    if S.recFile then S.recFile:close(); S.recFile = nil end
    S.rec = false
    S.armed, S.gen, S.refRate = false, nil, 0
    S.tauStep, S.seq = nil, nil
    -- A respawn ends any run and re-arms the edge, so a switch that is still ON starts a
    -- fresh run on the new car (one-shot, see init).
    S.tracking, S.trackSource, S.trackSwitchWas = false, nil, nil
    S.wheelRate, S.tau, S.tauRaw, S.force, S.wheelF = 0, 0, 0, 0, 0
    S.tuneAcc = 0
    S.integ, S.roadF, S.roadFEst = 0, 0, 0
    -- the tap window is per-vehicle; ownership of hydros.testHook is re-established by
    -- tapMaintain against the (possibly new) hydros module
    S.tapInstalled = nil
    S.tapSum, S.tapN, S.tapDispl, S.tapTerm = 0, 0, 0, 0
    -- navigation: disengage on respawn (route is per-level, not per-vehicle)
    if nav then nav.active = false end
    release()
end
M.reset = guarded('reset', resetImpl)

local function settingsChangedImpl()
    -- the engine may rebuild the FFB interfaces here; we only read gates, so nothing to rewire
end
M.settingsChanged = guarded('settingsChanged', settingsChangedImpl)

-- Engine contract (verified in lua/vehicle/controller.lua):
--   per-controller persistence hooks are serialize() -> data  and  deserialize(data)
--   There is NO per-controller destroy() hook, so any file handle must be closed in
--   reset() (Ctrl+R / respawn) rather than in a destructor.
function M.serialize()  return nil end          -- nothing worth persisting
function M.deserialize(data) end

function M.destroy()   -- not called by the engine; kept for manual teardown
    if S.recFile then S.recFile:close(); S.recFile = nil end
    S.rec = false
    tapUninstall()
    release()
    _G.autopilotCtl = nil
end

-- ---------------------------------------------------------------------------
--  NAVIGATION (M5+M6 MVP): heading-error P controller with fixed look-ahead
--
--  Receives a route (array of {x,y} world points) from the GE side, finds the
--  look-ahead point a fixed distance ahead of the vehicle along the route,
--  computes heading error, and commands a steering reference via the existing
--  PID servo.
--
--  Control law:
--      headingError = normalizeAngle(carHeading - targetHeading)
--      S.ref = clamp(Kp_steer * headingError, -maxRef, maxRef)
--
--  The existing servo (kp/kd/ki/ffbCancel) then converts S.ref into wheel torque.
--  Kp_steer maps heading error (radians) to normalized lock units (±1 = ±lock/2).
--
--  Console:
--      autopilotCtl.setRoute({{x1,y1},{x2,y2},...})  -- push route
--      autopilotCtl.navigate(true|false)             -- engage/disengage
--      autopilotCtl.navStatus()                      -- debug info
-- ---------------------------------------------------------------------------

nav = {
    active     = false,
    route      = nil,     -- array of {x, y} waypoints
    routeLen   = 0,       -- total polyline length
    cumDist    = nil,     -- cumulative distance at each vertex
    idx        = 1,       -- nearest segment index (monotone forward tracking)
    lookaheadBase = 5.0,  -- fixed offset, meters
    lookaheadGain = 1.0,  -- gain: +1 m per (m/s) of speed
    kpSteer    = 1.0,     -- normalized lock units per radian heading error
    maxRef     = 0.95,    -- clamp on S.ref: +-95% of FULL steering lock. Kept below 1.0 so
                          -- the command never slams the wheel into the G29 hardware endstop
                          -- (which makes the servo oscillate against the stop). The feed-forward
                          -- reaches this at a heading error of maxWheelAngle; the heading PID is
                          -- clamped to a smaller band (hdMax) so it trims, never overrides.
    -- Sign mapping heading error -> steering reference. err = carHeading - targetHeading
    -- (clockwise-positive). To reduce a positive err the car must turn LEFT (decrease
    -- heading). Empirically (BeamNG 0.41 ETK): a POSITIVE S.ref drives the wheel to a
    -- NEGATIVE steering_deg = RIGHT steer. So LEFT = negative ref => steerSign = -1.
    -- With +1 the loop is POSITIVE feedback (the car sways/diverges); -1 is negative
    -- feedback (it converges). Verified live 2026-12-16.
    steerSign  = -1,
    -- Arrival / loss behavior: release the servo when the destination is reached or
    -- the route becomes unusable.
    arriveRadius   = 8.0,    -- release within this distance of the final point (m)
    lostCrossTrack = 150.0,  -- give up if the nearest route point stays farther (m)
    -- NOTE: there is deliberately NO reference (steering-command) filter. The servo's own
    -- force slew limit (cfg.slewMax) plus the wheel's physical inertia ramp the wheel, so
    -- the reference is applied directly. (The old 2 Hz refFilterHz low-pass was removed.)
    -- ---- heading-error PID state (the outer loop; gains live in cfg) ----
    hdInteg        = 0,      -- heading-error integral term (reference units)
    hdDerivF       = 0,      -- low-passed d(headingError)/dt (rad/s)
    hdErrPrev      = nil,    -- previous heading-error sample for the derivative (cfg.dMode=0 'err')
    headingPrev    = nil,    -- previous CAR heading for the yaw-rate derivative (cfg.dMode=1 'meas')
    slipErrPrev    = nil,    -- previous sideslip angle for the sideslip-rate derivative (session 15e)
    slipDerivF     = 0,      -- low-passed d(sideslip)/dt (rad/s)
    hdIntMax       = 0.5,    -- anti-windup clamp on the heading integral (reference units)
    ffRef          = 0,      -- debug: last feed-forward term
    pidRef         = 0,      -- debug: last heading-PID term (signed, steerSign applied)
    disarmReason   = nil,    -- set when nav auto-disengages ('arrived' / 'lost...')
    -- debug
    targetX    = 0,
    targetY    = 0,
    heading    = 0,
    targetHeading = 0,
    headingError = 0,
    distToTarget = 0,
    progress   = 0,       -- distance along route to nearest point
    lookahead  = 5.0,     -- effective lookahead (computed each step)
    speed      = 0,       -- current speed (m/s)
    crossTrack = 0,       -- perpendicular distance to the route (m)
    reacquireDist = 40.0, -- if crossTrack exceeds this, full-scan to re-acquire
    progressSlack = 8.0,  -- m: forward-only progress clamp tolerance (noise). Prevents the
                          -- nearest-point search from snapping to an earlier/parallel leg on
                          -- side-by-side one-way roads or looping routes (the progress->0 bug).
    -- Lane keeping: offset the look-ahead target sideways off the centreline into a
    -- lane, using the game's own nav graph (mapmgr.mapData) the way the AI's driveInLane
    -- does. See computeLaneScalar below for the full model.
    laneFollow     = 1,      -- 1 = offset into a lane, 0 = follow the centreline (old behaviour)
    laneSide       = 0,      -- correct side: 0 = auto from rightHandDrive, +1 = right, -1 = left
    laneTurnAhead  = 30.0,   -- floor on the detection horizon (m)
    laneTurnTime   = 6.0,    -- (legacy) speed-scaled horizon; superseded by laneScanAhead below.
    laneScanAhead  = 0,      -- m: how far ahead along the route to look for the first sharp
                             -- corner. 0 = scan the WHOLE remaining route, so the turn-side lane
                             -- is chosen the INSTANT a corner is known to lie ahead, independent
                             -- of speed (the earliest possible decision). Set >0 to cap the
                             -- horizon (e.g. 120) if you prefer to merge only when closer.
    laneTurnMinRad = 0.35,   -- heading change (rad) over laneArc that counts as a turn (~20 deg)
    laneTurnSharp  = 0.30,   -- a SINGLE vertex turning >= this (rad, ~17 deg) is a corner outright
    laneArc        = 35.0,   -- m: heading change is accumulated only over this short arc, so a
                             -- long gentle road curve (which the centreline already follows) does
                             -- NOT latch a turn sign; only a concentrated intersection corner does.
    laneOffsetMax  = 4.0,    -- clamp on the lateral offset (m), guards bad radius data
    laneAtLookAhead = 1,     -- 1 = look up the lane model at the look-ahead point (correct
                             -- through turns); 0 = at the car position (old, wrong-lane bug).
    laneVirtualCorner = 1,   -- 1 = at a sharp corner, aim at the VIRTUAL CORNER (where the
                             -- approach-lane line and exit-lane line cross) instead of a point
                             -- `la` along the polyline. Pure-pursuit otherwise chords the corner
                             -- and clips the inside (oncoming) lane. 0 = plain look-ahead.
    laneVCLeftOnly = 1,      -- 1 = apply the virtual corner ONLY to LEFT turns. The L-path exists
                             -- to stop cutting the INSIDE lane, which is oncoming only for left
                             -- turns (we drive on the right). For RIGHT turns the inside is the
                             -- curb/our side (benign to cut) and the L-path turns in too late /
                             -- too wide, so right turns use the normal lane look-ahead. 0 = both.
    laneFillet = 0,          -- 1 = round the virtual corner with an arc (fillet) so the L is
                             -- trackable / less violent; 0 = sharp L (aim exactly at the vertex).
                             -- Default 0: raw L is clean for chained corners (verified). The
                             -- single-point fillet aim bulges the wrong side on left turns --
                             -- needs proper arc tracing before re-enabling.
    laneFilletScale = 0.7,   -- fillet radius = laneFilletScale * min(approach arm, exit arm).
                             -- Larger = rounder (gentler, but cuts a touch more inside).
    laneCornerMinRad = 0.8,  -- a corner's TOTAL turn (approach->exit) must be >= this (rad,
                             -- ~46 deg) to use the virtual corner. Rejects shallow lead-in
                             -- vertices (which the run-extender would inflate into a fake 90
                             -- deg L) and gentle curves -- the phantom / two-step / wrong-
                             -- direction L. Raise to reserve the L for genuinely sharp corners.
    laneCornerArmLen = 8.0,  -- m; length of each drawn L arm (visualizer). Arms are drawn
                             -- ALONG the lane directions from the corner V, not to pivot-offset
                             -- endpoints, so the L always reads as a proper corner.
    laneCornerStableDist = 8.0, -- m; distance behind/ahead of the pivot used to sample the
                             -- approach/exit DIRECTIONS. Anchoring to fixed arc-lengths (not
                             -- the neighbour vertex) makes them robust to the route being
                             -- re-rooted at the car each second.
    vcCache        = nil,    -- per-corner lane-scalar cache (see buildCorner)
    -- ---- OFFLINE ROUTE BAKER (port of generate_route.py; see routeBuilder.lua) ----
    -- Bake the coarse centreline route into a lane-offset + chamfered polyline ONCE
    -- per destination change, then pure-pursue it. This replaces the fragile per-frame
    -- lane model (computeLaneScalar + virtual corners) that churned as routePlanner
    -- re-rooted the path at the car. bakeRoute=1 turns it on; when a bake succeeds
    -- nav.baked=true and navStep skips the live lane/virtual-corner logic entirely.
    bakeRoute      = 1,      -- 1 = bake at setRoute, 0 = follow centreline with live lane logic
    bakeMatchMax   = 0.05,   -- m: keep a coarse point only if its nearest graph node is this close
    bakeMinTurnAngle = 50,   -- deg: chamfer corners sharper than this
    bakeMinTurnRadius = 5.0, -- m: chamfer cut-size cap
    baked          = false,  -- true = nav.route is a baked lane path (live lane logic bypassed)
    bakeErr        = nil,    -- last bake failure reason (nil = ok / not attempted)
    coarseRoute    = nil,    -- the raw centreline the bake was built from (for re-bake / debug)
    laneAcc        = 0,      -- scalar recompute timer
    laneScalar     = nil,    -- current signed lateral offset (m; + = geometric right)
    turnSign       = 0,      -- debug: last upcoming-turn sign seen by computeLaneScalar
    -- debug trace recorder (off by default; toggle via autopilotCtl.navTrace(true))
    traceOn        = false,
    traceBuf       = nil,
    traceAcc       = 0,
    -- path visualizer (off by default; toggle via autopilotCtl.viz(true)). Draws the MODIFIED
    -- nav line (route + lane offset + virtual-corner L) in-game via the GE debugDrawer.
    vizOn          = false,
    vizAcc         = 0,      -- last rebuild simTime
    vizStr         = nil,    -- cached serialized draw-segment table literal
    vizLen         = 60.0,   -- m of path ahead to draw
    vizStep        = 4.0,    -- m between lane-path samples
}

local function normalizeAngle(a)
    while a > math.pi do a = a - 2 * math.pi end
    while a < -math.pi do a = a + 2 * math.pi end
    return a
end

local function segDist2D(ax, ay, bx, by)
    local dx, dy = bx - ax, by - ay
    return math.sqrt(dx * dx + dy * dy)
end

-- 3D segment length. Used for cumulative route distance and nearest-point tracking so a
-- route that crosses itself in 2D (corkscrew ramp / bridge / multi-level) is separated by
-- HEIGHT. With a 2D metric a loop directly above/below the car is "nearest" and the car
-- skips the spiral and cuts straight across -- the exact bug this fixes.
local function segDist3D(ax, ay, az, bx, by, bz)
    local dx, dy, dz = bx - ax, by - ay, bz - az
    return math.sqrt(dx * dx + dy * dy + dz * dz)
end

-- Compute cumulative distances for the route polyline (3D arc length)
local function buildCumDist(route)
    local cum = {0}
    for i = 2, #route do
        cum[i] = cum[i-1] + segDist3D(route[i-1].x, route[i-1].y, route[i-1].z or 0,
                                      route[i].x,     route[i].y,     route[i].z or 0)
    end
    return cum, cum[#route]
end

-- Find the nearest point on the route to (px, py, pz), using 3D distance so vertically
-- separated self-crossings (ramps/bridges) are NOT mistaken for the current position.
-- If fullScan is true, search every segment (used to acquire/re-acquire lock).
-- Otherwise search a forward window around nav.idx (cheap tracking).
-- Returns the distance along the route to the nearest point.
local function nearestOnRoute(px, py, pz, fullScan)
    local route = nav.route
    if not route or #route < 2 then return 0 end
    pz = pz or 0

    local bestDist = math.huge
    local bestDistAlong = 0
    local idxBefore = nav.idx

    local startIdx, endIdx
    if fullScan then
        startIdx, endIdx = 1, #route - 1
    else
        -- Search from current index forward (with a small backward window for overshoot)
        startIdx = math.max(1, nav.idx - 2)
        endIdx = math.min(#route - 1, nav.idx + 20)
    end

    for i = startIdx, endIdx do
        local ax, ay, az = route[i].x, route[i].y, route[i].z or 0
        local bx, by, bz = route[i+1].x, route[i+1].y, route[i+1].z or 0
        local abx, aby, abz = bx - ax, by - ay, bz - az
        local apx, apy, apz = px - ax, py - ay, pz - az
        local abLen2 = abx * abx + aby * aby + abz * abz

        local t = 0
        if abLen2 > 0 then
            t = (apx * abx + apy * aby + apz * abz) / abLen2
            t = math.max(0, math.min(1, t))
        end

        local closestX = ax + t * abx
        local closestY = ay + t * aby
        local closestZ = az + t * abz
        local dx, dy, dz = px - closestX, py - closestY, pz - closestZ
        local dist = dx * dx + dy * dy + dz * dz   -- 3D: height separates self-crossings

        if dist < bestDist then
            bestDist = dist
            nav.idx = i
            bestDistAlong = nav.cumDist[i] + t * segDist3D(ax, ay, az, bx, by, bz)
        end
    end

    -- Forward-only clamp (normal tracking): the vehicle advances along the route, so forbid a
    -- large BACKWARD jump. On side-by-side one-way roads / looping routes the nearest polyline
    -- point can be an earlier leg a few metres away, which collapsed progress to 0 and broke the
    -- corner gate. Reject that and project onto the last-trusted segment instead. fullScan (a
    -- fresh route or a genuine re-acquire) is allowed to move freely.
    if not fullScan and nav.progress ~= nil and bestDistAlong < nav.progress - nav.progressSlack then
        local i = idxBefore
        local ax, ay, az = route[i].x, route[i].y, route[i].z or 0
        local bx, by, bz = route[i+1].x, route[i+1].y, route[i+1].z or 0
        local abx, aby, abz = bx - ax, by - ay, bz - az
        local abLen2 = abx * abx + aby * aby + abz * abz
        local t = 0
        if abLen2 > 0 then
            t = math.max(0, math.min(1, ((px - ax) * abx + (py - ay) * aby + (pz - az) * abz) / abLen2))
        end
        local cx, cy, cz = ax + t * abx, ay + t * aby, az + t * abz
        local dx, dy, dz = px - cx, py - cy, pz - cz
        bestDist = dx * dx + dy * dy + dz * dz
        bestDistAlong = nav.cumDist[i] + t * segDist3D(ax, ay, az, bx, by, bz)
        nav.idx = i
    end

    nav.crossTrack = math.sqrt(bestDist)
    return bestDistAlong
end

-- Find the look-ahead point: advance `la` meters along the route from `startDist`.
-- Returns (x, y, segIndex) of the look-ahead point (segIndex = the route segment it
-- lies on, used for the local tangent / lane normal).
local function lookAheadPoint(startDist, la)
    local route = nav.route
    local targetDist = startDist + la
    if targetDist >= nav.routeLen then
        -- Past the end: aim at the last point
        local last = route[#route]
        return last.x, last.y, #route - 1
    end

    -- Find the segment containing targetDist
    for i = 1, #route - 1 do
        if nav.cumDist[i+1] >= targetDist then
            local segLen = nav.cumDist[i+1] - nav.cumDist[i]
            local t = (segLen > 0) and (targetDist - nav.cumDist[i]) / segLen or 0
            local ax, ay = route[i].x, route[i].y
            local bx, by = route[i+1].x, route[i+1].y
            return ax + t * (bx - ax), ay + t * (by - ay), i
        end
    end

    -- Fallback: last point
    local last = route[#route]
    return last.x, last.y, #route - 1
end

-- ---------------------------------------------------------------------------
--  LANE KEEPING (lateral offset into the correct lane)
--
--  routePlanner.path is the road CENTERLINE, so following it drives mid-road. We
--  offset the look-ahead target sideways into a lane using the game's own nav graph
--  (mapmgr.mapData), mirroring the AI's driveInLane model (ai.lua getEdgeLaneConfig):
--    * each edge has a `lanes` string ("++--"): '+' = a lane flowing in our travel
--      direction (the CORRECT side), '-' = oncoming. Oriented to travel by flipping
--      when we go against the edge's inNode.
--    * lane width = (inRadius+outRadius)/#lanes ; road half-width = (inR+outR)/2.
--    * correct side (left/right of travel) = mapmgr.rules.rightHandDrive (nav.laneSide
--      overrides).
--    * lane SELECTION: hug the correct-side curb (outermost lane) when going straight
--      or turning toward the correct side (e.g. a right turn on a right-side road); pull
--      to the inner lane (nearest the centreline) when turning across. So on a multi-lane
--      road it takes the right-most lane for a right turn and the inner lane for a left
--      turn. Recomputed ~1 Hz (findBestRoad + route curvature ahead).
-- ---------------------------------------------------------------------------
local function flipLanes(s)
    local o = {}
    for i = #s, 1, -1 do
        local c = s:sub(i, i)
        o[#o+1] = (c == '+') and '-' or (c == '-' and '+' or c)
    end
    return table.concat(o)
end

-- The next INTERSECTION corner along the route within `ahead` metres of `progress`.
-- Returns +1 (right / clockwise), -1 (left), or 0 (no corner in the window).
--
-- A route mixes two very different bends:
--   * a long GENTLE road curve (many small per-vertex turns, e.g. +3..+7 deg each) that
--     the centreline ALREADY follows -- no lane change is needed for it; and
--   * a concentrated INTERSECTION corner (a few large per-vertex turns, e.g. -35/-45 deg)
--     where we must already be in the correct lane BEFORE arriving.
-- The old detector accumulated signed heading from the first vertex and returned the
-- first crossing of a small threshold, so a gentle pre-curve latched the WRONG sign and
-- masked the real corner until it was nearly on top of us (the open bug). We now detect a
-- corner by SHARPNESS: a single vertex turning >= laneTurnSharp, OR the heading change
-- accumulated over a SHORT arc (laneArc) exceeding laneTurnMinRad. A gentle curve spreads
-- its turn over hundreds of metres, so its change within any laneArc window stays below
-- the threshold and is correctly ignored; an intersection corner concentrates its turn and
-- fires as soon as it enters the (speed-aware) window.
local function upcomingTurn(progress, ahead)
    local route = nav.route
    if not route or #route < 3 then return 0 end
    local startIdx = 1
    for k = 1, #route - 1 do
        if nav.cumDist[k+1] >= progress then startIdx = k break end
    end
    -- sliding window of per-vertex heading changes spanning at most laneArc metres
    local win, winSum, wn = {}, 0.0, 0
    for k = startIdx + 1, #route do
        if nav.cumDist[k] - progress > ahead then break end
        if k < #route then
            local a, b, c = route[k-1], route[k], route[k+1]
            local h1 = math.atan2(b.x - a.x, b.y - a.y)
            local h2 = math.atan2(c.x - b.x, c.y - b.y)
            local d = normalizeAngle(h2 - h1)
            win[wn+1] = d; wn = wn + 1; winSum = winSum + d
            -- oldest vertex still in the window is (k - wn + 1); drop it while the arc is too long
            while wn > 0 and nav.cumDist[k] - nav.cumDist[k - wn + 1] > nav.laneArc do
                winSum = winSum - win[1]
                for j = 1, wn - 1 do win[j] = win[j+1] end
                win[wn] = nil; wn = wn - 1
            end
            if math.abs(d) >= nav.laneTurnSharp or math.abs(winSum) >= nav.laneTurnMinRad then
                return (winSum > 0) and 1 or -1
            end
        end
    end
    return 0
end

-- Signed lateral offset (m) toward the geometric-RIGHT normal.
-- Returns nil when the graph is unavailable (caller keeps the centreline).
local function computeLaneScalar(pos, dirVec, progress)
    nav.laneDbg = nil   -- clear stale model so navTrace reflects THIS call
    local md = mapmgr and mapmgr.mapData
    if not md or not md.graph then return nil end
    local ok, n1, n2 = pcall(mapmgr.findBestRoad, pos, dirVec)
    if not ok or not n1 or not n2 then return nil end
    local edge = md.graph[n1] and md.graph[n1][n2]
    if not edge then return nil end
    local r1 = md.radius[n1] or edge.inRadius  or 4.0
    local r2 = md.radius[n2] or edge.outRadius or 4.0
    local halfWidth = (r1 + r2) * 0.5
    -- orient the lanes string to our travel direction (n1 -> n2); '+' = lane legal for us
    local lanes, laneCount, ourLanes
    if edge.lanes and #edge.lanes > 0 then
        lanes = edge.lanes
        if edge.inNode and edge.inNode ~= n1 then lanes = flipLanes(lanes) end
        laneCount = #lanes
        ourLanes = 0
        for i = 1, laneCount do if lanes:sub(i, i) == '+' then ourLanes = ourLanes + 1 end end
    else
        laneCount = edge.oneWay and 1 or 2
        ourLanes = edge.oneWay and laneCount or (laneCount - math.floor(laneCount / 2))
    end
    if laneCount < 1 then laneCount = 1 end
    if ourLanes < 1 then ourLanes = 1 end
    local theirLanes = laneCount - ourLanes
    local laneW = (r1 + r2) / laneCount
    -- correct side: rightHandDrive means the driver sits on the RIGHT of the car, so
    -- traffic keeps to the LEFT; rightHandDrive=false => drive on the RIGHT. nav.laneSide
    -- overrides (0=auto).
    local rhs = mapmgr.rules and mapmgr.rules.rightHandDrive
    local correctSign = (nav.laneSide and nav.laneSide ~= 0) and nav.laneSide or (rhs and -1 or 1)
    -- upcoming turn. Detection horizon is decoupled from speed: by default (laneScanAhead=0)
    -- we scan the WHOLE remaining route, so the first sharp corner anywhere ahead is found
    -- immediately and we start merging into its lane as early as physically possible. A
    -- >0 laneScanAhead caps that horizon. laneTurnAhead is a floor so we always look at least
    -- that far (covers the case where the corner is just past a very short route tail).
    local ahead
    if nav.laneScanAhead and nav.laneScanAhead > 0 then
        ahead = nav.laneScanAhead
    else
        ahead = nav.routeLen - progress
    end
    ahead = math.max(ahead, nav.laneTurnAhead)
    local turnSign = upcomingTurn(progress, ahead)
    nav.turnSign = turnSign
    -- lane choice:
    --   one-way (no oncoming lanes on this edge): all lanes are legal, so take the lane on
    --     the TURN side -- this is what selects the LEFT lane for a left turn.
    --   two-way: our lanes are confined to the correct side. Hug the curb when going
    --     straight or turning to our side; pull to the inner lane (nearest the centre)
    --     when turning across (e.g. a left turn on a right-side road).
    local offset
    if theirLanes <= 0 then
        local side = (turnSign ~= 0) and turnSign or correctSign
        offset = side * (halfWidth - laneW * 0.5)
    elseif turnSign == 0 or turnSign == correctSign then
        offset = correctSign * (halfWidth - laneW * 0.5)
    else
        offset = correctSign * (laneW * 0.5)
    end
    offset = clamp(offset, -nav.laneOffsetMax, nav.laneOffsetMax)
    -- debug: capture the matched lane model (read by navTrace)
    nav.laneDbg = { n1=n1, n2=n2, lanes=lanes, ourLanes=ourLanes, theirLanes=theirLanes,
                    laneW=laneW, halfWidth=halfWidth, correctSign=correctSign, turnSign=turnSign }
    return offset
end

-- Arc-length / vertex helpers used by the shared corner model.
-- Point on the route polyline at arc-length d (clamped). Returns x,y,z,seg.
local function routePointAtArc(d)
    local route = nav.route
    if not route then return nil end
    if d <= 0 then local p = route[1]; return p.x, p.y, p.z, 1 end
    if d >= nav.routeLen then local p = route[#route]; return p.x, p.y, p.z, #route - 1 end
    for i = 1, #route - 1 do
        if nav.cumDist[i+1] >= d then
            local a, b = route[i], route[i+1]
            local segLen = nav.cumDist[i+1] - nav.cumDist[i]
            local t = segLen > 0 and (d - nav.cumDist[i]) / segLen or 0
            return a.x + (b.x-a.x)*t, a.y + (b.y-a.y)*t, a.z + (b.z-a.z)*t, i
        end
    end
    local p = route[#route]; return p.x, p.y, p.z, #route - 1
end

-- Signed heading change at vertex k (segment k-1->k to segment k->k+1).
local function vertexTurn(k)
    local route = nav.route
    if not route or k < 2 or k >= #route then return 0 end
    local a, b, c = route[k-1], route[k], route[k+1]
    return normalizeAngle(math.atan2(c.x-b.x, c.y-b.y) - math.atan2(b.x-a.x, b.y-a.y))
end

-- Last vertex of the sharp run starting at kStart (a 90 deg turn spans several vertices).
local function cornerRun(kStart)
    local route = nav.route
    local kEnd = kStart
    while kEnd + 2 <= #route do
        local a, b, c = route[kEnd], route[kEnd+1], route[kEnd+2]
        local d = normalizeAngle(math.atan2(c.x-b.x, c.y-b.y) - math.atan2(b.x-a.x, b.y-a.y))
        if math.abs(d) >= nav.laneTurnMinRad * 0.5 then kEnd = kEnd + 1 else break end
    end
    return kEnd
end

-- Canonical corner model shared by the aim (computeVirtualCorner) and the visualizer
-- (vizCorner) so they can never disagree. It:
--   * merges a run of vertices into ONE corner and takes the SHARPEST vertex as the pivot
--     (not the first vertex that trips the detector) -- removes the phantom L drawn on a
--     shallow lead-in vertex;
--   * gates on the corner's TOTAL turn (|approach->exit| >= laneCornerMinRad) so gentle
--     curves and shallow lead-ins that the run-extender would inflate into a fake 90 deg
--     corner are rejected (the two-step / wrong-direction L);
--   * samples the approach/exit DIRECTIONS from fixed arc-lengths behind/ahead of the pivot
--     (not the immediate neighbour vertex) and caches the lane scalars keyed by the pivot's
--     WORLD position until the car passes it -- so the route being re-rooted at the car each
--     second, and findBestRoad flickering between adjacent edges at the corner mouth, cannot
--     flip the geometry frame-to-frame.
-- Returns {kPivot,kEnd,dAx,dAy,dEx,dEy,as,es,turn,isLeft,Vx,Vy,t} or nil (not usable).
local function buildCorner(kStart, z, progress)
    local route = nav.route
    if not route or #route < 3 then return nil end
    if not kStart or kStart < 2 or kStart >= #route then return nil end
    local kEnd = cornerRun(kStart)
    if kEnd + 1 > #route then kEnd = #route - 1 end
    if kEnd < kStart then return nil end
    -- pivot = sharpest vertex in the run
    local kPivot, best = kStart, 0
    for k = kStart, kEnd do
        local m = math.abs(vertexTurn(k))
        if m > best then best = m; kPivot = k end
    end
    local px, py = route[kPivot].x, route[kPivot].y
    -- stable approach direction: a fixed distance BEHIND the pivot
    local bx, by = routePointAtArc(math.max(0, nav.cumDist[kPivot] - nav.laneCornerStableDist))
    if not bx then return nil end
    local dAx, dAy = px - bx, py - by
    local L1 = math.sqrt(dAx*dAx + dAy*dAy)
    if L1 < 1e-6 then return nil end
    dAx, dAy = dAx/L1, dAy/L1
    -- stable exit direction: a fixed distance AHEAD of the run end
    local ex0, ey0 = route[kEnd].x, route[kEnd].y
    local ax2, ay2 = routePointAtArc(math.min(nav.routeLen, nav.cumDist[kEnd] + nav.laneCornerStableDist))
    if not ax2 then return nil end
    local dEx, dEy = ax2 - ex0, ay2 - ey0
    local L2 = math.sqrt(dEx*dEx + dEy*dEy)
    if L2 < 1e-6 then return nil end
    dEx, dEy = dEx/L2, dEy/L2
    -- total-turn gate + turn sign (heading = atan2(east, north); left turn -> negative)
    local turn = normalizeAngle(math.atan2(dEx, dEy) - math.atan2(dAx, dAy))
    if math.abs(turn) < nav.laneCornerMinRad then return nil end
    local isLeft = turn < 0
    -- left-only gate: the inside lane is oncoming only for left turns (drive on the right).
    if nav.laneVCLeftOnly > 0 and not isLeft then return nil end
    -- lane scalars, cached per pivot world position until the car passes the pivot.
    local key = string.format('%.1f,%.1f', px, py)
    local c = nav.vcCache
    local as, es
    if c and c.key == key and progress < nav.cumDist[kPivot] then
        as, es = c.as, c.es
    else
        as = computeLaneScalar(vec3(px, py, z), vec3(dAx, dAy, 0), progress) or 0
        es = computeLaneScalar(vec3(ex0, ey0, z), vec3(dEx, dEy, 0), progress) or 0
        nav.vcCache = {key = key, as = as, es = es}
    end
    -- intersection of the approach-lane and exit-lane lines (both pass through the pivot,
    -- offset sideways by their lane scalar). This is the aim point V (the corner mouth).
    local den = dAx*dEy - dAy*dEx
    if math.abs(den) < 0.05 then return nil end   -- near-parallel: not a usable corner
    local nAx, nAy = dAy, -dAx
    local nEx, nEy = dEy, -dEx
    local Px, Py = px + as*nAx, py + as*nAy
    local Qx, Qy = px + es*nEx, py + es*nEy
    local t = ((Qx-Px)*dEy - (Qy-Py)*dEx) / den
    if t < 0 then return nil end   -- V lies behind the approach point: degenerate, fall back
    local Vx, Vy = Px + t*dAx, Py + t*dAy
    return {kPivot=kPivot, kEnd=kEnd, dAx=dAx, dAy=dAy, dEx=dEx, dEy=dEy,
            as=as, es=es, turn=turn, isLeft=isLeft, Vx=Vx, Vy=Vy, t=t}
end

-- Index of the next usable INTERSECTION corner ahead of `progress` within `ahead` m.
-- Returns (pivotIndex, runEnd). Merges the sharp run and returns its SHARPEST vertex as the
-- pivot; the total-turn gate lives in buildCorner, so a run that turns out not to be a real
-- corner simply yields nil from computeVirtualCorner / vizCorner (caller advances past kEnd).
local function nextCornerIndex(progress, ahead)
    local route = nav.route
    if not route or #route < 3 then return nil end
    local startIdx = 1
    for k = 1, #route - 1 do
        if nav.cumDist[k+1] >= progress then startIdx = k break end
    end
    local win, winSum, wn = {}, 0.0, 0
    for k = startIdx + 1, #route do
        if nav.cumDist[k] - progress > ahead then break end
        if k < #route then
            local d = vertexTurn(k)
            win[wn+1] = d; wn = wn + 1; winSum = winSum + d
            while wn > 0 and nav.cumDist[k] - nav.cumDist[k - wn + 1] > nav.laneArc do
                winSum = winSum - win[1]
                for j = 1, wn - 1 do win[j] = win[j+1] end
                win[wn] = nil; wn = wn - 1
            end
            if math.abs(d) >= nav.laneTurnSharp or math.abs(winSum) >= nav.laneTurnMinRad then
                local kEnd = cornerRun(k)
                local kPivot, best = k, 0
                for kk = k, kEnd do
                    local m = math.abs(vertexTurn(kk))
                    if m > best then best = m; kPivot = kk end
                end
                return kPivot, kEnd
            end
        end
    end
    return nil
end

-- Controller aim at the virtual corner: returns the intersection point (Vx,Vy) of the
-- approach-lane and exit-lane lines, so the car drives straight to the corner mouth then
-- turns instead of chording across it. Uses the shared buildCorner model (merged pivot +
-- total-turn gate + stable, cached directions). Returns nil when there is no usable corner
-- (caller falls back to the normal lane look-ahead). laneFillet=1 rounds the aim with the
-- arc sagitta (parked default 0 -- needs proper arc tracing to be clean).
local function computeVirtualCorner(kStart, z, progress)
    local c = buildCorner(kStart, z, progress)
    if not c then return nil end
    local dAx, dAy, dEx, dEy = c.dAx, c.dAy, c.dEx, c.dEy
    local Vx, Vy = c.Vx, c.Vy
    if nav.laneFillet <= 0 then return Vx, Vy end
    -- (parked) single-point fillet: pull V toward the corner interior along the bisector by
    -- the arc sagitta s = r*(1/sin(phi/2)-1). Only used inside the tangent-in distance.
    local bisx, bisy = dEx - dAx, dEy - dAy
    local bL = math.sqrt(bisx*bisx + bisy*bisy)
    if bL < 1e-6 then return Vx, Vy end
    bisx, bisy = bisx/bL, bisy/bL
    local cosphi = (-dAx)*dEx + (-dAy)*dEy
    local phi = math.acos(math.max(-1, math.min(1, cosphi)))
    local sinHalf = math.sin(phi * 0.5)
    if sinHalf < 1e-3 then return Vx, Vy end   -- near U-turn: no fillet
    local r = nav.laneFilletScale * nav.laneCornerStableDist
    local cornerDist = nav.cumDist[c.kPivot] - progress
    local trim = r / math.tan(phi * 0.5)
    if cornerDist > trim then return Vx, Vy end
    local s = r * (1/sinHalf - 1)
    return Vx + s*bisx, Vy + s*bisy
end

-- Disengage navigation and release the servo (arrival or lost route).
local function navDisarm(reason)
    nav.active = false
    nav.disarmReason = reason
    nav.hdInteg, nav.hdDerivF, nav.hdErrPrev, nav.headingPrev = 0, 0, nil, nil   -- clear heading PID state
    nav.slipErrPrev, nav.slipDerivF = nil, 0   -- clear the sideslip-rate derivative state
    S.armed = false
    S.gen = nil
    release()
end

-- Navigation step: called from servoStep (at the servo rate) when nav is active.
-- Computes the heading-error reference, low-pass filters it, and sets S.ref.
-- Returns true to continue servoing, or false if it disengaged (arrived / lost).
navStep = function(sdt)
    -- Route gone (cleared by the GE after the destination was removed): disarm.
    if not nav.route or nav.routeLen < 1 then
        navDisarm('lost: no route')
        return false
    end

    -- Vehicle position, heading, and speed
    local pos = obj:getPosition()
    -- TRUE heading from the forward vector. obj:getDirection() is 180 deg off
    -- (it returns atan2(-fv.x, -fv.y)), so it must NOT be used here. We use the
    -- same atan2(east, north) convention as the target heading below.
    local fv = obj:getForwardVector()
    local carHeading = math.atan2(fv.x, fv.y)
    local vel = obj:getVelocity()
    local speed = math.sqrt(vel.x * vel.x + vel.y * vel.y)
    nav.speed = speed

    -- Speed-dependent look-ahead: max(minLookahead, laK * speed^laA).
    -- Replaces the old base + gain*speed. minLookahead is the low-speed floor; laA shapes
    -- the growth (a=1 linear, a=0.5 sqrt). At standstill la = minLookahead.
    local la = 0
    if speed > 0.05 and cfg.laK > 0 then
        la = cfg.laK * (speed ^ cfg.laA)
    end
    la = math.max(cfg.minLookahead, la)
    nav.lookahead = la

    -- Find nearest point on route. Re-acquire with a full scan if we've lost the
    -- route (large cross-track, e.g. after a respawn relocated the car off-route).
    local fullScan = (nav.crossTrack > nav.reacquireDist)
    local progress = nearestOnRoute(pos.x, pos.y, pos.z, fullScan)
    nav.progress = progress

    -- Arrival: within arriveRadius of the final route point -> release the servo.
    local last = nav.route[#nav.route]
    local fdx, fdy = pos.x - last.x, pos.y - last.y
    nav.distToTarget = math.sqrt(fdx * fdx + fdy * fdy)  -- distance to destination
    if nav.distToTarget <= nav.arriveRadius then
        navDisarm('arrived')
        return false
    end

    -- Lost: even after re-acquire the route is unusably far away -> give up.
    if nav.crossTrack > nav.lostCrossTrack then
        navDisarm('lost: cross-track ' .. string.format('%.0f', nav.crossTrack) .. ' m')
        return false
    end

    -- Look-ahead target point (on the centreline) + its segment index for the tangent
    local laX, laY, laSeg
    if progress >= nav.routeLen - la then
        laX, laY, laSeg = last.x, last.y, #nav.route - 1   -- near the end: aim at the end
    else
        laX, laY, laSeg = lookAheadPoint(progress, la)
    end

    -- Lane keeping: offset the look-ahead target sideways into the correct lane.
    -- This is the OLD per-frame live model (computeLaneScalar + virtual corners). It is
    -- used ONLY when offline baking is DISABLED (nav.bakeRoute <= 0). When baking is on,
    -- nav.route is (or will be) the baked lane path and navStep pure-pursues it; we must
    -- NOT run this live model in the meantime, because it is the known wrong-side-into-
    -- oncoming path (see HANDOVER sessions 9-10) -- exactly the bug that appears if the
    -- bake has not loaded mapData yet. While baking is pending we follow the centreline.
    if nav.laneFollow > 0 and nav.bakeRoute <= 0 and not nav.baked then
        nav.laneAcc = (nav.laneAcc or 0) + sdt
        if nav.laneAcc >= 1.0 then
            nav.laneAcc = 0
            -- Look up the road at the LOOK-AHEAD point (with the route-forward direction),
            -- NOT under the car. The offset scalar is applied across the route segment at
            -- the look-ahead (its normal), so the lane MODEL (which road, lanes, side) must
            -- match that same road. If we instead used the car's position mid-turn, the
            -- scalar would come from the road we are LEAVING (e.g. "left side of the one-way
            -- approach to set up a left turn") while the normal comes from the road we are
            -- ENTERING -- the product points into the oncoming lane of the new road (the
            -- wrong-lane-into-the-turn bug). laneAtLookAhead=0 reverts to the car position.
            local qPos, qDir
            if nav.laneAtLookAhead > 0 and laSeg and laSeg >= 1 and laSeg < #nav.route then
                local ax, ay = nav.route[laSeg].x, nav.route[laSeg].y
                local bx, by = nav.route[laSeg+1].x, nav.route[laSeg+1].y
                local L = math.sqrt((bx-ax)*(bx-ax) + (by-ay)*(by-ay))
                -- findBestRoad needs a real vec3 (it calls :xnormOnLine etc.), not a plain table.
                qPos = vec3(laX, laY, pos.z)
                if L > 0 then qDir = vec3((bx-ax)/L, (by-ay)/L, 0)
                else qDir = obj:getDirectionVector() end
            else
                qPos = pos
                qDir = obj:getDirectionVector()
            end
            nav.laneScalar = computeLaneScalar(qPos, qDir, progress)
        end
        -- Virtual corner: when the next sharp corner is within one look-ahead hop (the
        -- regime where pure-pursuit would chord across it), aim at the intersection of the
        -- approach-lane and exit-lane lines -> drive to the corner mouth then turn, clearing
        -- the inside/oncoming lane. Farther out, use the normal lane-offset look-ahead (which
        -- follows the road curve). laneVirtualCorner=0 disables.
        local vcx, vcy
        if nav.laneVirtualCorner > 0 then
            local scanAhead = (nav.laneScanAhead and nav.laneScanAhead > 0) and nav.laneScanAhead or (nav.routeLen - progress)
            scanAhead = math.max(scanAhead, nav.laneTurnAhead)
            local kC = nextCornerIndex(progress, scanAhead)
            if kC and (nav.cumDist[kC] - progress) <= la + 2.0 then
                vcx, vcy = computeVirtualCorner(kC, pos.z, progress)
            end
        end
        if vcx then
            nav.targetX, nav.targetY = vcx, vcy
            nav.virtCorner = 1
        else
            nav.virtCorner = 0
            local sc = nav.laneScalar
            if sc and sc ~= 0 and laSeg and laSeg >= 1 and laSeg < #nav.route then
                local ax, ay = nav.route[laSeg].x, nav.route[laSeg].y
                local bx, by = nav.route[laSeg+1].x, nav.route[laSeg+1].y
                local dx, dy = bx - ax, by - ay
                local L = math.sqrt(dx * dx + dy * dy)
                if L > 0 then
                    -- geometric-RIGHT unit normal = (Ty, -Tx); the scalar already carries the side
                    nav.targetX = laX + sc * (dy / L)
                    nav.targetY = laY + sc * (-dx / L)
                else
                    nav.targetX, nav.targetY = laX, laY
                end
            else
                nav.targetX, nav.targetY = laX, laY
            end
        end
    else
        nav.targetX, nav.targetY = laX, laY
    end

    -- Heading to target (atan2(east, north) = clockwise from +Y)
    local dx = nav.targetX - pos.x
    local dy = nav.targetY - pos.y
    nav.targetHeading = math.atan2(dx, dy)

    -- Heading error (car heading vs the look-ahead / target heading). This is BOTH the
    -- feed-forward input and the PID error.
    local e_h = normalizeAngle(carHeading - nav.targetHeading)
    nav.headingError = e_h
    nav.heading = carHeading

    -- SIDESLIP angle (session 15e): the signed angle from the car's heading to its VELOCITY vector,
    -- e_beta = normalizeAngle(velocityHeading - carHeading). When the car oversteers the rear steps
    -- out and the velocity vector lags the heading; steering back toward the velocity vector (pointing
    -- where you are actually going) is the textbook oversteer correction -- the classic ESC sideslip
    -- feedback. velHeading uses the same atan2(east,north) convention as carHeading. Near standstill
    -- velHeading is noisy, so this term only matters once the car is actually moving.

    -- ---- Steering control law: feed-forward (aim the front wheels at the look-ahead point)
    -- + a PID on the HEADING error (car heading vs target heading). There is deliberately NO
    -- cross-track term: with a well-tuned look-ahead, pure-pursuit already centers the car in
    -- steady state -- the look-ahead chord shortens the path radius, which balances the tyre
    -- slip angle in a corner -- so a separate lateral-distance controller only adds an
    -- unstable mode. The feed-forward maps heading error to normalized lock so a heading error
    -- of maxWheelAngle (the front-wheel angle at FULL steering input) commands FULL lock:
    -- refFF = headingError / maxWheelAngleRad, clamped to +-1 (this IS the proportional
    -- response). The heading PID adds a tunable P/I/D on the SAME error (P default 0). Both
    -- carry nav.steerSign (negative feedback; see nav.steerSign).
    local mwaRad = (cfg.maxWheelAngle and cfg.maxWheelAngle > 0)
        and (cfg.maxWheelAngle * math.pi / 180) or math.rad(30)

    -- Feed-forward: wheels aimed at the look-ahead point (the proportional response).
    local ff = nav.steerSign * clamp(e_h / mwaRad, -1, 1)
    nav.ffRef = ff

    -- Heading-error PID (reference units), clamped to a trim band so it refines but never
    -- overrides the feed-forward. The derivative is ON THE MEASUREMENT (cfg.dMode=1 'meas', the
    -- default): it differentiates the CAR's own yaw rate d(carHeading)/dt, NOT the heading error.
    -- This is a yaw-rate damper and it removes the reference-derivative kick: the baked path is
    -- only chamfered (50 deg / 5 m), so its tangent STEPS at each route vertex and d(targetHeading)/dt
    -- spikes there; differentiating the heading error carried that spike into hdKd and jolted the
    -- wheel at node boundaries. Yaw rate is continuous, so the D term is smooth. cfg.dMode=0 'err'
    -- reverts to the legacy derivative-on-error d(headingError)/dt. P and I always act on the raw
    -- heading error e_h; only D is differentiated and low-passed (cfg.hdDerivHz).
    local dRaw = 0
    if sdt and sdt > 0 then
        if cfg.dMode ~= nil and cfg.dMode < 0.5 then
            if nav.hdErrPrev ~= nil then dRaw = (e_h - nav.hdErrPrev) / sdt end
            nav.hdErrPrev = e_h
        else
            -- yaw rate from the WRAPPED heading delta: carHeading = atan2(fv.x,fv.y) sweeps the
            -- whole circle and wraps at +-pi, so normalizeAngle the per-step difference first.
            if nav.headingPrev ~= nil then dRaw = normalizeAngle(carHeading - nav.headingPrev) / sdt end
            nav.headingPrev = carHeading
        end
    end
    local ad = 1 - math.exp(-(sdt or 0) * 2 * math.pi * (cfg.hdDerivHz or 1.0))
    nav.hdDerivF = nav.hdDerivF + ad * (dRaw - nav.hdDerivF)

    -- Heading trim (reference units), clamped to one trim band (hdMax) so it refines but never
    -- overrides the feed-forward. Three terms:
    --  * SIDESLIP feedback  -cfg.hdKslip * e_beta  (session 15e): steers back toward the velocity
    --    vector to catch oversteer. It REPLACED the heading-P, which was redundant with the
    --    feed-forward (both proportional to the heading error; that gain is 1/maxWheelAngle). The
    --    NEGATIVE sign is because pid is multiplied by steerSign(-1) below: a positive sideslip
    --    (velocity to the RIGHT of the nose, e.g. rear stepping out in a LEFT turn) must command a
    --    RIGHT steer to catch it, so -k_beta*e_beta * steerSign = + (right).
    --  * integral  hdInteg  (on the heading error e_h, anti-windup below) for a steady heading offset.
    --  * yaw-rate D  cfg.hdKd * hdDerivF  (session 15d; derivative-on-measurement, dMode=1 'meas'
    --    differentiates the CAR yaw rate so it never receives the reference-derivative kick at route
    --    vertices; dMode=0 'err' reverts to the legacy heading-error derivative).
    local velHeading = math.atan2(vel.x, vel.y)
    local e_beta = normalizeAngle(velHeading - carHeading)
    nav.sideslip = e_beta
    -- Speed gate (session 15e): atan2(vel.x,vel.y) is degenerate near standstill (vel ~ 0 -> the heading
    -- is noise), so ramp the sideslip feedback from 0 at cfg.slipSpdMin (2 m/s) to full at cfg.slipSpdFull
    -- (10 m/s), linear between. Below the floor the term contributes nothing; at/above the ceiling it is
    -- full strength. slipScale is the multiplier applied to the sideslip term (and reported for debug).
    local smin  = cfg.slipSpdMin or 2.0
    local sfull = cfg.slipSpdFull or 10.0
    local slipScale
    if sfull > smin and speed > smin then
        slipScale = (speed - smin) / (sfull - smin)
        if slipScale > 1 then slipScale = 1 end
    else
        slipScale = (speed >= sfull) and 1 or 0
    end
    nav.slipScale = slipScale
    -- SIDESLIP-RATE derivative (session 15e): d(e_beta)/dt phase-lead term that compensates for the
    -- system delay (actuator + tyre + servo lag) so the oversteer correction ANTICIPATES the tail
    -- stepping out instead of reacting after beta has already grown. Wrap-safe difference (e_beta is
    -- normalizeAngle'd so it can jump +-2pi). Gated by slipScale (beta itself is degenerate near
    -- standstill) and low-passed at cfg.hdDerivHz (the SAME corner as the heading D - one knob, minimum
    -- delay; differentiating atan2(vel) amplifies noise so it is not left fully raw). While
    -- gated (slipScale<=0) the filter state is cleared and e_beta is tracked, so ramp-up starts clean.
    local betaDotRaw = 0
    if sdt and sdt > 0 then
        if slipScale > 0 then
            if nav.slipErrPrev ~= nil then betaDotRaw = normalizeAngle(e_beta - nav.slipErrPrev) / sdt end
            nav.slipErrPrev = e_beta
        else
            nav.slipErrPrev = e_beta
            nav.slipDerivF = 0
        end
    end
    local ad2 = 1 - math.exp(-(sdt or 0) * 2 * math.pi * (cfg.hdDerivHz or 1.0))
    nav.slipDerivF = nav.slipDerivF + ad2 * (betaDotRaw - nav.slipDerivF)
    -- pid = [P on sideslip] + [D on sideslip rate] + [heading I] + [yaw-rate D], clamped to one trim band.
    -- The sideslip D carries the SAME sign as the P (both steer the nose toward the velocity vector):
    -- betaDot>0 (beta growing, e.g. rear stepping out) -> more counter-steer, EARLIER (phase lead).
    local pid = clamp(-cfg.hdKslip * slipScale * e_beta - (cfg.hdKslipD or 0) * slipScale * nav.slipDerivF
                      + nav.hdInteg + cfg.hdKd * nav.hdDerivF,
                      -(cfg.hdMax or 0.5), (cfg.hdMax or 0.5))
    nav.pidRef = nav.steerSign * pid

    local refRaw = ff + nav.pidRef
    local ref = clamp(refRaw, -nav.maxRef, nav.maxRef)
    -- Conditional anti-windup: integrate the heading error only while the total reference is
    -- NOT saturated (freeze it exactly when the wheels are already at the limit).
    if cfg.hdKi > 0 and ref == refRaw then
        nav.hdInteg = clamp(nav.hdInteg + cfg.hdKi * e_h * (sdt or 0),
                            -nav.hdIntMax, nav.hdIntMax)
    end

    -- No reference filter: the steering command is applied directly to S.ref. The servo's
    -- own force slew limit (cfg.slewMax) plus the wheel's physical inertia ramp the wheel,
    -- so the reference itself is not smoothed.
    S.ref = ref
    S.refRate = 0

    -- Debug trace recorder: sample the lane-decision state so a drive can be replayed
    -- offline (read autopilotCtl.navTrace() after driving). Guarded off by default.
    if nav.traceOn then
        nav.traceAcc = nav.traceAcc + sdt
        if nav.traceAcc >= 0.4 then
            nav.traceAcc = 0
            local b = nav.traceBuf
            local d = nav.laneDbg
            b[#b+1] = {t=obj:getSimTime(), prog=progress, sp=speed, off=nav.laneScalar,
                       sign=nav.turnSign, ct=nav.crossTrack, la=nav.lookahead, vc=nav.virtCorner or 0,
                       rc=nav.routeChanges or 0,
                       ourLanes=d and d.ourLanes or -1, theirLanes=d and d.theirLanes or -1,
                       laneW=d and d.laneW or 0, cs=d and d.correctSign or 0}
            if #b >= 400 then nav.traceOn = false end
        end
    end

    return true
end

-- ---------------------------------------------------------------------------
--  PATH VISUALIZER (debug): draws the MODIFIED navigation line (route + lane
--  offset + virtual-corner L) in-game. Built in the vehicle VM (which has mapmgr /
--  computeLaneScalar), pushed to the GE extension (autopilotNav) which calls
--  debugDrawer. Toggle with autopilotCtl.viz(true|false). M.debugDraw is registered
--  by the controller manager at spawn (cacheAllControllerFunctions) and called every
--  render frame, so the drawn lines persist across the render.
-- ---------------------------------------------------------------------------

-- Point on the route at arc-length d (reuses lookAheadPoint with la=0).
local function routePointAt(d)
    local x, y, seg = lookAheadPoint(d, 0)
    local z = (nav.route[seg] and nav.route[seg].z) or 0
    return x, y, z, seg
end

-- Lane-offset point and raw centreline point at arc-length d.
local function lanePointAt(d, z)
    local cx, cy, cz, seg = routePointAt(d)
    local a, b = nav.route[seg], nav.route[seg+1]
    if not a or not b then return cx, cy, cz, cx, cy, cz end
    local dx, dy = b.x - a.x, b.y - a.y
    local L = math.sqrt(dx*dx + dy*dy)
    if L < 1e-6 then return cx, cy, cz, cx, cy, cz end
    local dirx, diry = dx/L, dy/L
    local sc = computeLaneScalar(vec3(cx, cy, z), vec3(dirx, diry, 0), d) or 0
    return cx + sc*diry, cy + sc*(-dirx), cz, cx, cy, cz   -- right normal = (diry,-dirx)
end

-- Virtual-corner L for the visualizer. Uses the shared buildCorner model, then draws the two
-- arms ALONG the lane directions (P = V - arm*dA, Q = V + arm*dE) rather than to the pivot-
-- offset endpoints -- so the L always reads as a proper corner even when the approach and
-- exit lane offsets are legitimately on opposite sides (one-way approach -> two-way exit).
-- Returns Px,Py, Vx,Vy, Qx,Qy, isLeft, or nil (no usable corner / right turn when left-only).
local function vizCorner(kStart, z, progress)
    local c = buildCorner(kStart, z, progress)
    if not c then return nil end
    local arm = nav.laneCornerArmLen
    local Px, Py = c.Vx - arm*c.dAx, c.Vy - arm*c.dAy
    local Qx, Qy = c.Vx + arm*c.dEx, c.Vy + arm*c.dEy
    return Px, Py, c.Vx, c.Vy, Qx, Qy, c.isLeft
end

-- Build a Lua-table-literal string of draw segments for the GE to render. Each segment:
-- {x1,y1,z1,x2,y2,z2,r,g,b}. Colors: gray=route centreline, green=lane-offset path,
-- yellow=virtual-corner L, red=current look-ahead target (cross + car->target line).
local function buildVizPath()
    local pos = obj:getPosition()
    local z = pos.z
    local prog = nav.progress or 0
    local d0 = math.max(0, prog - 5)
    local d1 = math.min(nav.routeLen, prog + nav.vizLen)
    local segs = {}
    local function add(x1,y1,z1,x2,y2,z2,r,g,b)
        segs[#segs+1] = string.format('{%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f}',
            x1,y1,z1,x2,y2,z2,r,g,b)
    end
    local step = nav.vizStep
    if nav.baked then
        -- BAKED mode: green = the baked lane path the car actually follows (nav.route);
        -- blue = the raw vanilla centreline (nav.coarseRoute) for comparison. Draw both as
        -- vertex polylines clipped to the window by arc length. (The old computeLaneScalar
        -- overlay is NOT applied -- it would double-offset the already-baked path.)
        local function drawPolyline(poly, cum, r, g, b)
            local have = false
            local px, py, pz
            for i = 1, #poly do
                local di = cum[i]
                if di >= d0 - step and di <= d1 + step then
                    if have then add(px, py, pz, poly[i].x, poly[i].y, poly[i].z or 0, r, g, b) end
                    px, py, pz = poly[i].x, poly[i].y, poly[i].z or 0
                    have = true
                end
            end
        end
        -- coarse cumulative distance (cheap, ~133 pts, rebuilt per 0.1 s viz refresh)
        local cc = { [1] = 0 }
        for i = 2, #nav.coarseRoute do
            local a, b = nav.coarseRoute[i-1], nav.coarseRoute[i]
            cc[i] = cc[i-1] + math.sqrt((b.x-a.x)^2 + (b.y-a.y)^2 + ((b.z or 0)-(a.z or 0))^2)
        end
        drawPolyline(nav.coarseRoute, cc, 0.0, 0.3, 1.0)   -- blue = vanilla centreline
        drawPolyline(nav.route, nav.cumDist, 0.0, 1.0, 0.0) -- green = baked lane path
    else
        local pLX,pLY,pLZ, pCX,pCY,pCZ, have = nil,nil,nil,nil,nil,nil,false
        local d = d0
        while d <= d1 do
            local lx, ly, lz, cx, cy, cz = lanePointAt(d, z)
            if have then
                add(pCX,pCY,pCZ, cx,cy,cz, 0.0,0.3,1.0)      -- blue route (vanilla reference)
                add(pLX,pLY,pLZ, lx,ly,lz, 0.0,1.0,0.0)      -- green lane path
            end
            pLX,pLY,pLZ, pCX,pCY,pCZ = lx,ly,lz, cx,cy,cz
            have = true
            d = d + step
        end
    end
    -- corners ahead: draw the L (yellow) for the ones the controller would actually use.
    -- Only in NON-baked mode: in baked mode the corners are already chamfered into nav.route
    -- and buildCorner/nextCornerIndex (the live model) would be misleading on it.
    local kC, kEnd = (not nav.baked) and nextCornerIndex(prog, nav.vizLen) or nil, nil
    local guard = 0
    while kC and guard < 8 do
        local Px,Py,Vx,Vy,Qx,Qy = vizCorner(kC, z, prog)
        if Px then
            add(Px,Py,z, Vx,Vy,z, 1.0,1.0,0.0)
            add(Vx,Vy,z, Qx,Qy,z, 1.0,1.0,0.0)
        end
        guard = guard + 1
        kC, kEnd = nextCornerIndex(math.max(prog, (nav.cumDist[kEnd] or prog) + 1), nav.vizLen)
    end
    -- current look-ahead target: red cross + car->target line (only while navigating, so an
    -- idle/stale targetX,Y doesn't draw a line to the origin)
    if nav.active and nav.targetX then
        local tx, ty = nav.targetX, nav.targetY
        local s = 1.5
        add(pos.x,pos.y,pos.z, tx,ty,z, 1.0,0.0,0.0)
        add(tx-s,ty,z, tx+s,ty,z, 1.0,0.0,0.0)
        add(tx,ty-s,z, tx,ty+s,z, 1.0,0.0,0.0)
    end
    return '{' .. table.concat(segs, ',') .. '}'
end

-- Controller render-frame hook (registered by the controller manager at spawn). Rebuilds
-- the path at ~10 Hz and pushes a draw command to the GE every frame so the lines persist.
M.debugDraw = function(focusPos)
    if not nav.vizOn or not nav.route or nav.routeLen < 2 then return end
    local now = obj:getSimTime()
    if nav.vizStr == nil or (now - (nav.vizAcc or 0)) >= 0.1 then
        nav.vizStr = buildVizPath()
        nav.vizAcc = now
        obj:queueGameEngineLua('autopilotNav.setVizPath(' .. nav.vizStr .. ')')
    end
    obj:queueGameEngineLua('autopilotNav.drawViz()')
end

function M.viz(on)
    nav.vizOn = (on == true)
    if not nav.vizOn then
        nav.vizStr = nil
        obj:queueGameEngineLua('autopilotNav.clearViz()')
    end
    return 'viz: ' .. (nav.vizOn and 'ON' or 'OFF')
end

-- ---------------------------------------------------------------------------
--  Navigation public API
-- ---------------------------------------------------------------------------

-- routeBuilder module (vehicle VM). Loaded lazily and cached. It is a faithful
-- port of generate_route.py that reads the LIVE mapmgr graph (no file I/O), and
-- bakes the coarse centreline into a lane-offset + chamfered polyline. See
-- routeBuilder.lua for the algorithm and ref/export_README.md for the data model.
local routeBuilder = nil
local function loadRouteBuilder()
    if routeBuilder ~= nil then return routeBuilder end
    for _, p in ipairs({
        'mods/unpacked/autopilot_probe/lua/vehicle/controller/autopilot/routeBuilder.lua',
        'lua/vehicle/controller/autopilot/routeBuilder.lua',
    }) do
        local chunk = loadfile(p)
        if chunk then
            local ok, mod = pcall(chunk)
            if ok and type(mod) == 'table' and mod.build then
                routeBuilder = mod
                return mod
            end
        end
    end
    return nil
end

-- Bake nav.coarseRoute into nav.route (the finished lane path). Sets nav.baked on
-- success. Returns true on success, false on any failure (nav.route left untouched
-- so the caller can fall back to the raw centreline + live lane logic).
local function bakeCurrentRoute()
    nav.baked = false
    nav.bakeErr = nil
    if nav.bakeRoute <= 0 or not nav.coarseRoute then return false end
    local rb = loadRouteBuilder()
    if not rb then nav.bakeErr = 'routeBuilder not found'; return false end
    local ok, det, err = pcall(rb.build, nav.coarseRoute, {
        matchMax        = nav.bakeMatchMax,
        minTurnAngleDeg = nav.bakeMinTurnAngle,
        minTurnRadius   = nav.bakeMinTurnRadius,
    })
    if not ok then nav.bakeErr = 'threw: ' .. tostring(det); return false end
    if not det then nav.bakeErr = tostring(err); return false end
    nav.route = det
    nav.baked = true
    return true
end

-- Rebuild the arc-length tables + re-anchor progress after nav.route changed
-- (bake swap). Keeps nav.idx/progress consistent with the new polyline.
local function rebuildRouteTablesAndAnchor()
    nav.cumDist, nav.routeLen = buildCumDist(nav.route)
    nav.idx = 1
    nav.vcCache = nil
    local pos = obj:getPosition()
    nav.progress = nearestOnRoute(pos.x, pos.y, pos.z, true)
end

-- Deferred bake: if baking is on but the bake has not run yet (mapData was not loaded
-- when setRoute/navigate fired), bake it now that the graph is available. Called from
-- the 1 Hz nav poll so a fresh engage before mapData loads still ends up on the baked
-- lane path within a second, instead of following the centreline (or worse, the old
-- wrong-side live lane model, which is gated off while bakeRoute > 0).
deferredBakeIfNeeded = function()
    if nav.bakeRoute <= 0 or nav.baked or not nav.coarseRoute then return end
    -- The graph is built lazily; ask for it (idempotent) so a fresh engage before it
    -- loaded still ends up baked within a second.
    if not (mapmgr and mapmgr.mapData and mapmgr.mapData.graph) then
        if mapmgr and mapmgr.requestMap then pcall(mapmgr.requestMap) end
        return
    end
    if bakeCurrentRoute() then
        rebuildRouteTablesAndAnchor()
        log('I', 'autopilot', 'deferred route bake succeeded: ' .. #nav.route .. ' pts')
    end
end

function M.setRoute(path)
    -- path: array of {x, y} or {x, y, z} tables
    if type(path) ~= 'table' or #path < 2 then
        nav.route, nav.routeLen, nav.cumDist = nil, 0, nil
        nav.coarseRoute, nav.baked, nav.bakeErr = nil, false, nil
        return 'route cleared (need >= 2 points)'
    end
    -- Normalize to {x, y, z} (z kept for 3D self-crossing disambiguation)
    local route = {}
    for i = 1, #path do
        route[i] = {x = path[i].x, y = path[i].y, z = path[i].z or 0}
    end
    nav.coarseRoute = route          -- keep the raw centreline (bake source / debug)
    nav.routeChanges = (nav.routeChanges or 0) + 1   -- diagnostic: in-game re-route count
    -- Bake ONCE (setRoute only fires on a genuine destination change -- the GE
    -- hashes the route on its destination, so routePlanner re-rooting does not
    -- re-trigger it). On any failure fall back to the raw centreline; nav.baked
    -- stays false so the live lane logic still runs.
    local baked = bakeCurrentRoute()
    if not baked then nav.route = route end
    nav.cumDist, nav.routeLen = buildCumDist(nav.route)
    nav.idx = 1
    nav.vcCache = nil   -- new route -> drop the per-corner lane-scalar/direction cache
    -- Acquire the true nearest point immediately (the car is not necessarily at the
    -- route start -- e.g. a respawn moved it elsewhere on the map).
    local pos = obj:getPosition()
    nav.progress = nearestOnRoute(pos.x, pos.y, pos.z, true)
    local how = baked and ('baked from ' .. #route .. ' coarse pts')
        or ('centreline' .. (nav.bakeErr and (' [' .. nav.bakeErr .. ']') or ''))
    return string.format('route set: %d pts (%s), %.0f m total, nearest at %.0f m (crossTrack %.1f m)',
        #nav.route, how, nav.routeLen, nav.progress or 0, nav.crossTrack or 0)
end

function M.navigate(on)
    if on then
        if not nav.route or nav.routeLen < 1 then
            return 'ERROR: no route set'
        end
        -- Re-acquire the nearest point in case the car moved since the route was set.
        local pos = obj:getPosition()
        nearestOnRoute(pos.x, pos.y, pos.z, true)
        nav.active = true
        S.armed = true
        S.gen = nil  -- stop any test track
        nav.disarmReason = nil
        -- reset the heading-error PID so a fresh engage starts from a clean integral/derivative
        nav.hdInteg, nav.hdDerivF, nav.hdErrPrev, nav.headingPrev = 0, 0, nil, nil
        nav.slipErrPrev, nav.slipDerivF = nil, 0   -- clear the sideslip-rate derivative state
        -- Ensure the nav graph (lanes + radii) is loaded so lane keeping can run.
        -- mapmgr.mapData is nil for a player car until requested; this is async and may
        -- take a frame, so the first steps simply follow the centreline until it arrives.
        if (nav.laneFollow > 0 or nav.bakeRoute > 0) and mapmgr and mapmgr.requestMap then
            pcall(mapmgr.requestMap)
        end
        -- If setRoute ran before mapData was loaded, the bake failed then; retry now
        -- that the graph is (or is about to be) available. A successful re-bake swaps
        -- nav.route to the lane path and rebuilds the arc-length tables.
        if nav.bakeRoute > 0 and not nav.baked and nav.coarseRoute
            and mapmgr and mapmgr.mapData and mapmgr.mapData.graph then
            if bakeCurrentRoute() then
                rebuildRouteTablesAndAnchor()
            end
        end
        return string.format('navigation engaged (nearest at %.0f m, crossTrack %.1f m)',
            nav.progress or 0, nav.crossTrack or 0)
    else
        nav.active = false
        return 'navigation disengaged'
    end
end

-- One-press engage/disengage for the keybind (M6). The vehicle VM is authoritative
-- on nav.active, so the decision lives here (the GE just forwards the keypress and
-- keeps the route mirror fresh). Three cases, per spec:
--   currently autodriving      -> stop navigation AND disarm the servo (release torque).
--   not driving, route present -> engage navigation (arm the servo, drive to destination).
--   not driving, no route      -> do nothing.
-- NOTE: navigate(false) alone is NOT enough to stop -- it clears nav.active but leaves
-- S.armed true, so the PID would keep holding the last reference. We must clear S.armed
-- and release() (see servoStep: `if not S.armed then ... release()`).
function M.toggleDrive()
    if nav.active then
        nav.active = false
        nav.disarmReason = 'keybind stop'
        S.armed, S.gen, S.refRate = false, nil, 0
        release()
        return 'autodrive stopped (servo disarmed)'
    elseif nav.route and nav.routeLen >= 1 then
        return M.navigate(true)
    else
        return 'no navigation route - doing nothing'
    end
end

function M.navStatus()
    return {
        active = nav.active,
        routePoints = nav.route and #nav.route or 0,
        routeLen = nav.routeLen,
        progress = nav.progress,
        idx = nav.idx,
        crossTrack = nav.crossTrack,
        lookahead = nav.lookahead,
        lookaheadBase = nav.lookaheadBase,
        lookaheadGain = nav.lookaheadGain,
        speed = nav.speed,
        kpSteer = nav.kpSteer,
        maxRef = nav.maxRef,
        steerSign = nav.steerSign,
        arriveRadius = nav.arriveRadius,
        disarmReason = nav.disarmReason,
        heading = nav.heading,
        targetHeading = nav.targetHeading,
        headingError = nav.headingError,
        targetX = nav.targetX,
        targetY = nav.targetY,
        distToTarget = nav.distToTarget,
        ref = S.ref,
        laneFollow = nav.laneFollow,
        laneOffset = nav.laneScalar,
        laneSide = nav.laneSide,
        turnSign = nav.turnSign,
        virtCorner = nav.virtCorner,
        routeChanges = nav.routeChanges,
        baked = nav.baked,
        bakeErr = nav.bakeErr,
        coarsePoints = nav.coarseRoute and #nav.coarseRoute or 0,
        -- steering-law diagnostics + live cfg knobs
        hdInteg = nav.hdInteg,
        hdDerivF = nav.hdDerivF,
        ffRef = nav.ffRef,
        pidRef = nav.pidRef,
        dMode = (cfg.dMode ~= nil and cfg.dMode < 0.5) and 'err' or 'meas',
        dModeNum = cfg.dMode,
        hdDerivHz = cfg.hdDerivHz,
        hdMax = cfg.hdMax,
        maxWheelAngle = cfg.maxWheelAngle,
        minLookahead = cfg.minLookahead,
        laK = cfg.laK,
        laA = cfg.laA,
        hdKslip = cfg.hdKslip,
        hdKslipD = cfg.hdKslipD,
        slipDerivF = nav.slipDerivF,
        slipScale = nav.slipScale,
        slipSpdMin = cfg.slipSpdMin,
        slipSpdFull = cfg.slipSpdFull,
        hdKi = cfg.hdKi,
        hdKd = cfg.hdKd,
        sideslip = nav.sideslip,
    }
end

function M.navTune(kpSteer, lookaheadBase, lookaheadGain, maxRef, refFilterHz, arriveRadius, laneFollow, laneSide, laneTurnTime, laneArc, laneTurnMinRad, laneTurnSharp, laneScanAhead, laneAtLookAhead, laneVirtualCorner, laneFillet, laneFilletScale, laneVCLeftOnly, laneCornerMinRad, laneCornerArmLen)
    if kpSteer then nav.kpSteer = kpSteer end
    if lookaheadBase then nav.lookaheadBase = lookaheadBase end
    if lookaheadGain then nav.lookaheadGain = lookaheadGain end
    if maxRef then nav.maxRef = maxRef end
    -- refFilterHz is a retained positional placeholder only (the reference filter was
    -- removed); it is intentionally ignored. Use navTune2 for the active nav-law knobs.
    if arriveRadius then nav.arriveRadius = arriveRadius end
    if laneFollow ~= nil then nav.laneFollow = laneFollow end
    if laneSide ~= nil then nav.laneSide = laneSide end
    if laneTurnTime then nav.laneTurnTime = laneTurnTime end
    if laneArc then nav.laneArc = laneArc end
    if laneTurnMinRad then nav.laneTurnMinRad = laneTurnMinRad end
    if laneTurnSharp then nav.laneTurnSharp = laneTurnSharp end
    if laneScanAhead ~= nil then nav.laneScanAhead = laneScanAhead end
    if laneAtLookAhead ~= nil then nav.laneAtLookAhead = laneAtLookAhead end
    if laneVirtualCorner ~= nil then nav.laneVirtualCorner = laneVirtualCorner end
    if laneFillet ~= nil then nav.laneFillet = laneFillet end
    if laneFilletScale ~= nil then nav.laneFilletScale = laneFilletScale end
    if laneVCLeftOnly ~= nil then nav.laneVCLeftOnly = laneVCLeftOnly end
    if laneCornerMinRad ~= nil then nav.laneCornerMinRad = laneCornerMinRad end
    if laneCornerArmLen ~= nil then nav.laneCornerArmLen = laneCornerArmLen end
    return string.format('nav: kpSteer=%.2f laBase=%.1f laGain=%.2f maxRef=%.2f steerSign=%d arrive=%.1fm laneFollow=%d laneSide=%d scanAhead=%.0fm arc=%.0fm minRad=%.2f sharp=%.2f atLA=%d virtC=%d fillet=%d fScale=%.2f vcLeftOnly=%d cornerMin=%.2f armLen=%.1f',
        nav.kpSteer, nav.lookaheadBase, nav.lookaheadGain, nav.maxRef, nav.steerSign, nav.arriveRadius, nav.laneFollow, nav.laneSide, nav.laneScanAhead, nav.laneArc, nav.laneTurnMinRad, nav.laneTurnSharp, nav.laneAtLookAhead, nav.laneVirtualCorner, nav.laneFillet, nav.laneFilletScale, nav.laneVCLeftOnly, nav.laneCornerMinRad, nav.laneCornerArmLen)
end

-- Console tuning for the new steering law (the sliders are the primary path; this is the
-- no-respawn console twin). navTune2(maxWheelAngle, minLookahead, laK, laA, hdKslip, hdKi, hdKd,
-- maxRef, hdKslipD). Any nil arg is left unchanged. Writes LIVE cfg only (never the menu records).
function M.navTune2(maxWheelAngle, minLookahead, laK, laA, hdKslip, hdKi, hdKd, maxRef, hdKslipD)
    if maxWheelAngle ~= nil then cfg.maxWheelAngle = clamp(finite(maxWheelAngle, cfg.maxWheelAngle), 5, 90) end
    if minLookahead  ~= nil then cfg.minLookahead  = clamp(finite(minLookahead,  cfg.minLookahead),  2, 40) end
    if laK           ~= nil then cfg.laK           = clamp(finite(laK,           cfg.laK),           0, 5) end
    if laA           ~= nil then cfg.laA           = clamp(finite(laA,           cfg.laA),           0.2, 2.0) end
    if hdKslip       ~= nil then cfg.hdKslip       = clamp(finite(hdKslip,       cfg.hdKslip),       0, 5) end
    if hdKi          ~= nil then cfg.hdKi          = clamp(finite(hdKi,          cfg.hdKi),          0, 2) end
    if hdKd          ~= nil then cfg.hdKd          = clamp(finite(hdKd,          cfg.hdKd),          0, 5) end
    if maxRef        ~= nil then nav.maxRef        = clamp(finite(maxRef,        nav.maxRef),        0.1, 0.95) end
    if hdKslipD      ~= nil then cfg.hdKslipD      = clamp(finite(hdKslipD,      cfg.hdKslipD),      0, 5) end
    return string.format('nav law: maxWheelAngle=%.0f deg minLA=%.1f laK=%.2f laA=%.2f hdKslip=%.3f hdKslipD=%.3f hdKi=%.3f hdKd=%.3f maxRef=%.2f',
        cfg.maxWheelAngle, cfg.minLookahead, cfg.laK, cfg.laA, cfg.hdKslip, cfg.hdKslipD, cfg.hdKi, cfg.hdKd, nav.maxRef)
end

-- Derivative-mode console twin for the yaw damper. navDamp(dMode, hdDerivHz, hdMax, hdIntMax)
-- sets the heading-PID D-knobs live (no respawn). dMode: 'meas' (yaw-rate D, default) or
-- 'err' (legacy heading-error D) - the same thing the $ap_dmode two-stop slider sets (1=meas, 0=err).
-- hdDerivHz is the derivative low-pass corner (raise to ~3-5 Hz so the damper passes the weave);
-- hdMax is the D/PID trim band. These write LIVE cfg (hdIntMax stays on nav), so the $ap_dhz /
-- $ap_hdmax / $ap_dmode sliders win again once the slider poll is unpaused (menuSync(false) to let
-- the console value stand). nil args unchanged. A mode switch clears the derivative history of both
-- modes so the first step after switching is clean.
function M.navDamp(dMode, hdDerivHz, hdMax, hdIntMax)
    if dMode ~= nil then
        if dMode == 'meas' then cfg.dMode = 1
        elseif dMode == 'err' then cfg.dMode = 0
        elseif dMode == 0 or dMode == 1 then cfg.dMode = dMode
        else return 'dMode must be "meas"/"err" (or 1/0)' end
    end
    if hdDerivHz ~= nil then cfg.hdDerivHz = clamp(finite(hdDerivHz, cfg.hdDerivHz), 0.1, 20) end
    if hdMax      ~= nil then cfg.hdMax      = clamp(finite(hdMax,      cfg.hdMax),      0.05, 1.0) end
    if hdIntMax   ~= nil then nav.hdIntMax   = clamp(finite(hdIntMax,   nav.hdIntMax),   0.05, 1.0) end
    nav.hdErrPrev, nav.headingPrev = nil, nil
    return string.format('nav D: dMode=%s hdDerivHz=%.2f hdMax=%.2f hdIntMax=%.2f',
        (cfg.dMode ~= nil and cfg.dMode < 0.5) and 'err' or 'meas', cfg.hdDerivHz, cfg.hdMax, nav.hdIntMax)
end

-- Bake toggle + on-demand re-bake. navBake(true|false) turns the offline baker on/off
-- and re-bakes the current coarse route immediately. navBake() with no arg re-bakes
-- the current route (useful after changing bakeMatchMax / turn-angle knobs live).
function M.navBake(on)
    if on ~= nil then nav.bakeRoute = (on and 1 or 0) end
    if not nav.coarseRoute then return 'no coarse route to bake (bakeRoute='..nav.bakeRoute..')' end
    if nav.bakeRoute <= 0 then
        -- turning baking off: revert nav.route to the raw centreline + live lane logic
        nav.route = nav.coarseRoute
        nav.baked = false
        nav.cumDist, nav.routeLen = buildCumDist(nav.route)
        nav.idx = 1
        nav.vcCache = nil
        local pos = obj:getPosition()
        nav.progress = nearestOnRoute(pos.x, pos.y, pos.z, true)
        return 'baking OFF (centreline + live lane logic)'
    end
    local ok = bakeCurrentRoute()
    nav.cumDist, nav.routeLen = buildCumDist(nav.route)
    nav.idx = 1
    nav.vcCache = nil
    local pos = obj:getPosition()
    nav.progress = nearestOnRoute(pos.x, pos.y, pos.z, true)
    local s = routeBuilder and routeBuilder.stats() or {}
    return string.format('baking %s: %d pts from %d coarse (junctions %d, laneAdj %d, chamferPasses %d, startPrepended %s, destAppended %s)%s',
        ok and 'ON' or 'FAILED', #nav.route, #nav.coarseRoute,
        s.junctions or 0, s.laneAdjs or 0, s.chamferPasses or 0,
        tostring(s.prependedStart), tostring(s.appendedDestination),
        (not ok and nav.bakeErr) and (' ['..nav.bakeErr..']') or '')
end

-- Export the CURRENT route (nav.coarseRoute) + node-matching diagnostics to a CSV so
-- the matching can be inspected offline (why initial points get dropped, path gaps).
-- autopilotCtl.exportRoute()            -> ref/current_route.csv
-- autopilotCtl.exportRoute('<path>')    -> custom path (relative to game root)
function M.exportRoute(name)
    name = name or 'mods/unpacked/autopilot_probe/ref/current_route.csv'
    if not nav.coarseRoute then return 'no coarse route to export' end
    local rb = loadRouteBuilder()
    if not rb then return 'routeBuilder not loaded' end
    local res, err = rb.exportRoute(nav.coarseRoute, name, { matchMax = nav.bakeMatchMax })
    if not res then return 'export failed: ' .. tostring(err) end
    return string.format('exported %s: %d pts, %d matched, %d dropped',
        res.path, res.points, res.matched, res.dropped)
end

-- Debug trace recorder control. navTrace(true) starts sampling the lane-decision state
-- (progress, speed, laneOffset, turnSign, crossTrack, lookahead) every 0.4 s; navTrace()
-- returns a compact trace; navTrace(false) stops. Returns a summary string.
function M.navTrace(on)
    if on == true then
        nav.traceBuf = {}
        nav.traceAcc = 0
        nav.traceOn = true
        return 'navTrace: recording'
    elseif on == false then
        nav.traceOn = false
        return 'navTrace: stopped, n='..(nav.traceBuf and #nav.traceBuf or 0)
    end
    local b = nav.traceBuf
    if not b then return 'navTrace: no buffer' end
    local out = {}
    for i = 1, #b do
        local s = b[i]
        out[i] = string.format('t%.1f prog%.0f sp%.1f off%.2f sign%+d ct%.1f la%.0f vc%d rc%d ourL%d theirL%d laneW%.1f cs%+d',
            s.t, s.prog or 0, s.sp or 0, s.off or 0, s.sign or 0, s.ct or 0, s.la or 0, s.vc or 0, s.rc or 0,
            s.ourLanes or -1, s.theirLanes or -1, s.laneW or 0, s.cs or 0)
    end
    return table.concat(out, '\n')
end

return M
