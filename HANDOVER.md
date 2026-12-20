# HANDOVER — BeamNG autopilot mod

Control laws, equations, and algorithms are in **`README.md`**. This file holds only the
**current state**, **next steps**, and **gotchas** (things already paid for — do not re-derive).

---

## Current state (2026-12-20)

**Steering-only Path A autopilot.** Steers the physical wheel via FFB torque; driver keeps
full authority. No throttle/brake layer (M4) — the player drives speed by hand.

**Architecture — offline-baked route (live).** The game exposes no lane-offset line, so the
coarse nav route (road centerline) is baked **once per destination change** into a detailed
lane-offset + chamfered path (`routeBuilder.lua`, port of `generate_route.py`), then
pure-pursued. The bake runs ONCE per destination, never per-frame. `mapmgr.mapData` is lazy,
so a fresh engage self-heals via `deferredBakeIfNeeded()` in the 1 Hz poll. Verified end-to-end
to set destinations (user-tested): bake == Python to 1 mm; 0 off-road AND 0 wrong-side on
baked points.

**Servo (closed-loop wheel position).** PID + road-force feed-forward (reaction cancellation
from a read-only physics tap), conditional anti-windup, slew limit, speed-independent command
domain (divide by `coefCurrent`). Tuned at-speed (60 km/h, ±20% square): settle 1.10 s,
ssErr 0.0019 norm, asymmetry eliminated, IAE 0.317.

**Navigation law (`navStep`).** Feed-forward (aim wheels at look-ahead; gain
$1/\text{maxWheelAngle}$) + a heading **trim** band (`hdMax`) carrying: sideslip feedback
(oversteer correction, speed-gated), sideslip-rate derivative (phase lead), heading integral,
and a **yaw-rate D** (derivative-on-measurement — no jolt at route-vertex boundaries, damps the
\>50 km/h weave). No cross-track term (removed as unstable/unnecessary). Look-ahead
$\max(minLA, laK\cdot v^{laA})$. `maxRef=0.95` (below the G29 endstop). All terms verified
no-actuation (sign, saturation, gating, additive combination).

**Defaults (cfg == jbeam == TUNE_MAP, verified for all knobs).**
Servo: kp50 kd5 ki30 intMax8 ffbCancel0.7 forceMax10 slewMax150 posFilterHz20.
Nav: maxWheelAngle45 minLookahead5 laK2 laA0.8 hdKslip0.2 hdKslipD0.2 hdKi0 hdKd0.1
hdDerivHz100 hdMax0.9 dMode1 slipSpdMin2 slipSpdFull10.
A car whose committed config already carries overrides keeps those (the poll reads committed
values, which win over the jbeam default); a fresh/default spawn gets the new defaults.

**Controller reload path.** Only a **part re-apply** (`set_config` with the part, slot
`licenseplate_design_2_1` = part `autopilot_unit`) reloads controller Lua — pass `"vars":{...}`
in the same call to preserve tuning values. `Ctrl+R`/`reset_vehicle` do NOT reload Lua.

---

## Next steps

1. **Sweep the nav law on a real drive** (needs player throttle — steering-only). The
   heading-only law + sideslip terms are verified no-actuation but NOT yet tuned on real
   corners at speed.
   - \>50 km/h weave: raise `$ap_hdkd` (yaw-rate D) from ~0.2, keep `$ap_dhz` high (3–5 Hz
     minimum, 100 = raw), raise `$ap_hdmax` to ~0.8 if the trim saturates. Complementary:
     lengthen look-ahead (`$ap_lak`/`$ap_laa`) and/or raise `maxWheelAngle` at speed to lower
     the effective steering gain.
   - Oversteer (tail pushing wide): raise `$ap_hdslip` from ~0.2 until caught without inducing
     understeer/wobble; add `$ap_hdslipd` if the P-only correction feels too late.
2. **M4 corner-speed control** — auto-slow for sharp baked corners (a sharp 90° corner is
   untrackable above ~15–20 km/h). The enabler for higher speed.
3. **Real-time traffic-avoidance layer** (separate, NOT baked into the route).
4. **M7 safety/arbitration** — driver-override detection (torque/angle disagreement), e-stop,
   graceful disengage. Nav already disarms on arrival/loss.
5. **Servo follow-ups:** sweep speed (30/60/90/120 km/h) for optimal-gains-vs-speed and
   disturbance-vs-speed curves; friction split, band-split feedforward, sign auto-detect.
6. **Graph repair** (separate mod): the nav graph has authoring bugs (orphan source/sink
   nodes, missing links, e.g. DR139_1 zero incoming). The router must at least tolerate them.

**Rejected:** spline-through-waypoints for the node-boundary jolt (overshoot / corner-cut risk
on the lane-side-critical path + breaks Python/Lua sync). The jolt is a D-term artifact, fixed
at the signal level (yaw-rate D).

---

## Gotchas — do not re-derive

1. **`obj:getName()` does not exist in the vehicle VM on 0.41.** Use `v.data.model` / `obj:getID()`.
2. **`_G.autopilotProbeAck` nil is NOT evidence the mod is disabled** (that global was removed).
   Reliable enablement test (vehicle VM): `pcall(require,'controller/autopilot/autopilot')` → true.
3. **The part index is pure Lua, not native** (`jbeam/io.lua`, Lua-side caches). It scans only
   `ioCtx.preloadedDirs` (ETK: `/vehicles/etk800/`, `/vehicles/common/`) recursively. A jbeam at
   top-level `/vehicles/` is never scanned, restart or not.
4. **`metrics().roadF` and the CSV `roadF` column are 0 while the servo is DISARMED** — `roadFF()`
   only runs on servo paths. While disarmed `S.force=0`, so `hydros.forceAtDriver` IS the car's
   reaction; read that instead.
5. **Steering hydro `bcid` changes every respawn.** Never hardcode beam ids; select by
   `h.inputSource == "steering_input"`.
6. **Traffic AI is harmless** to `coefCurrent`; only the *player's* `ai.isDriving()` zeroes it.
7. **VLUA `log()` output is NOT reachable through `console_logs`.** Read state instead:
   `metrics()` carries `errors/lastError`, `sliderChanges/lastSliderChange`. `print()` from
   `vehicle_lua_eval` does come back in the eval's `output`.
8. **A jbeam `variables` row with an empty `unit` comes back as `unit="%"`** and the engine invents
   a display range. Fix: pass a real unit string AND pin the display with a 10th options-dict
   element `{"minDis":..,"maxDis":..,"stepDis":..}` (keep the 9-column header; the dict is an extra
   unnamed element). `stepDis` also sets the record's `.step`.
9. **The engine DOES resolve `$var` references inside a controller-named jbeam section** — they
   arrive in `init(data)` as numbers (spawn-time values for free). The slider poll makes them live.
10. **`set_config` respawn does not always keep position** (observed relocation to the gridmap
    default spawn, left rolling). Plan for it; `teleport_vehicle` afterwards if placement matters.
11. **Writing a tuning-variable record (UI *or* Lua) COMMITS vehicle config → RESPAWNS the vehicle.**
    Doing it from inside the physics step is FATAL (physics-rate `$ap_pid` write → spawn errors →
    full game crash). HARD RULE: menu records are READ-ONLY to the controller; `tune()` never
    mirrors into them; the switch is an edge trigger. For console sweeps use `menuSync(false)` to
    pause the poll. Never touch a slider during a measurement run.
12. **The sim appears to pause while the tuning menu is open** (controller `simTime` barely advances).
13. **0.41 has NO boolean tuning-variable type** (`toggle/bool/boolean/switch/checkbox/onoff` are
    silently dropped). Only `"range"` registers. A switch = a range pinned to two stops
    (`0..100` with `{"stepDis":100}`).
14. **`Ctrl+R` / `reset_vehicle(mode="spawn")` do NOT reload controller Lua.** Only a part re-apply
    (`set_config` with the part) does — pass `"vars":{...}` to preserve tuning values across it.
15. **The real FFB gate is `FFBID >= 0 and playerInfo.anyPlayerSeated`** (`hydros.lua:212`), and the
    SAME condition gates the wheel→road passthrough (`:304`). While closed, `forceAtDriver` AND
    `steering.val` both sit at exactly 0 even though `curForceLimit`/`coefCurrent`/`realdt` look
    healthy — the "dead seam" signature. `FFBID` is readable via `hydros.getFFBID()`; `-1` during a
    respawn until the wheel driver re-registers. `playerInfo` is a VLUA global.
16. **`guarded()`'s error path must reach `release()`** — forward-declare `local release` ABOVE
    `guarded()`, and define it as an **assignment** (`release = function()`), because a later
    `local function release()` would shadow the upvalue and leave it nil (vehicle teardown).
17. **Two safety margins were REMOVED on 2026-12-16 at the player's request — do not "restore"
    without asking.** (a) `headroom = 1.0` (was 0.70): at full authority, saturating the game's
    clamp also clips the driver's own contribution, so driver override weakens exactly when the
    servo pulls hardest. (b) The test-track speed gate is deleted (square wave sweeps at any
    airspeed). The old `k(v)=8.0+1.61v` fit and the "untrackable above ~9/34 km/h" figures are
    STALE/deleted; the qualitative conclusion (holding a large angle gets harder with speed; the
    servo loses authority rather than being clamped) stands. `ffbCancel` is the real way to keep
    authority at speed. `headroom` is file-only (not a slider, not in `tune()`).
18. **An FFB response-correction curve breaks the `roadFF()` identity.** With `responseCorrected=true`
    (`hydros.lua:554`), `forceAtDriver = getDriverForce(forceAtWheel)` is a pre-distortion, so
    `roadF = forceAtDriver − sign·force` is no longer an identity and any `forceAtDriver` figure is
    driver-space, not torque. This is why the tap (`roadFSrc=1`) is the default source.
19. **`vehicleFFBForceCoef` is 12 on the ETK, 1.2 on stock** (`= FFBcoef*1.2`; ETK `FFBcoef=10`).
    The factored junction is `coefCurrent*(kveh*wheelDispl + ext)` with `kveh=12` for this car —
    do not hardcode 12. `tapKveh()` mirrors the rule dynamically.
20. **A tuning-slider drag respawns the car then ramps `curForceLimit` back from 0 at ~1 unit/s**,
    confounding a menu A/B for the first ~10 s. For A/B use `menuSync(false)` + `tune()` (no respawn).
21. **`$ap_ffb` is PERCENT (0–100); the controller divides by 100.** Slider "1" → `ffbCancel=0.01`.
22. **`coefCurrent` exactly `100` with `ffbID = -1` means no FFB device reached the vehicle at all**
    (100 is the stock default `wheelFFBForceCoef`; a real wheel sets 30/300). Both FFB and the
    wheel→road passthrough are dead; the car looks unresponsive and the servo reports `ceiling=0`.
    Not a mod fault. Check `ffbID`/`coefCurrent` before debugging anything else.
23. **`roadF` and `physF` can differ by ~1.3 in the CSV while agreeing to RMS 0.023** — sampling
    phase (recorder 50 Hz vs servo/tap fold 100 Hz), not a bug. Judge the tap by RMS, never by max.
24. **Short test segments give contradictory results — use ≥16 reference edges (≥40 s at 0.2 Hz)
    per gain set, and rank on MAX settle, not median.** The integral's tail risk only shows in the tail.
25. **0.41 DOES have internal FFB damping** (`hydros.lua:237-257`, a virtual mass-spring-damper,
    cap `wheelFFBDampCoefLimit=5`, no slider). With the wheels jacked in the air the wheel still
    resists turning — that is this damper, not the road. `ffbCancel`/`ffbCancelIdle` remove the road
    reaction but NOT this damper. The `ffbSpeedFast=1.389 m/s` step (30→300) is the game's "Reduce
    strength while parked" option, not a mod artifact.
26. **LuaJIT `math.atan` is SINGLE-ARGUMENT** — `math.atan(dx,dy)` returns `atan(dx)`, dropping `dy`
    with no error. Always use `math.atan2(y,x)`.
27. **`obj:getDirection()` is 180° off** (returns `atan2(-fv.x,-fv.y)`). Compute heading from the
    forward vector: `carHeading = math.atan2(fv.x, fv.y)`.
28. **Neither a `scripts/<mod>/modScript.lua` `update()` nor a mid-session-loaded GE extension's
    `update()` is dispatched by the engine.** Drive cross-VM polls from the vehicle controller's
    proven 2 kHz `update` via `obj:queueGameEngineLua('autopilotNav.requestRoute()')`.
29. **Navigation heading→steering sign is INVERTED relative to the servo's `cfg.sign`.** With
    `err = carHeading - targetHeading` and a positive `S.ref` driving a RIGHT steer, negative
    feedback needs `steerSign = -1`. This is SEPARATE from the servo's internal `cfg.sign=-1`
    (torque→wheel); do not conflate them.
30. **`obj:queueGameEngineLua('<expr>')` runs `<expr>` in the GE VM with NO pcall** — a nil global
    there is a FATAL LUA ERROR repeating at the call rate. Put the guard INSIDE the queued string.
    `extensions.load(name)` is CACHED (won't re-run); to hot-reload:
    `package.loaded['autopilotNav']=nil; _G.autopilotNav=require('autopilotNav')`.
31. **Route tracking MUST be 3D, and z MUST be carried through the GE→vehicle serialization.**
    2D nearest-point jumps progress on self-crossing routes (corkscrew/bridge). Use 3D distance in
    `buildCumDist`/`nearestOnRoute`; heading/look-ahead stay 2D. A FLAT self-crossing (same z) is
    not disambiguated — only the monotone forward window protects it.
32. **How BeamNG's AI keeps to the correct lane (the data model the baked route replicates).**
    - Nav graph `mapmgr.mapData` = `{graph, positions, radius, edgeList, edgeListCount}`. Nodes sit
      on the road CENTERLINE with a `radius` (≈ road half-width, ~4 m on WCU). Edge fields:
      `lanes, oneWay, inNode, outNode, inPos, inRadius, outRadius, len, drivability, gated, speedLimit, eId`.
    - Lane model `ai.getEdgeLaneConfig(from,to)`: a `lanes` STRING, `+` = flows with travel (correct
      side), `-` = oncoming. Synthesized if absent (oneWay → all `+`; two-way → per-side lanes ordered
      by `rightHandDrive`). Flipped by `flipLanes` when travelling against the edge `inNode`.
    - **No per-lane geometry anywhere.** Lane centers are synthesized: `laneW=(r1+r2)/laneCount`,
      offset along the geometric-right normal `(dy,-dx)` of travel.
    - Every edge is stored TWICE (same `eId`, both endpoints' adjacency), identical data — A→B and
      B→A carry NO directional meaning; dedupe by `eId`. Direction lives ONLY in `lanes` +
      `inNode`/`outNode`. `lanes` is oriented inNode→outNode; index 0 = leftmost, grows toward
      geometric-RIGHT.
    - **`mapmgr.rules.rightHandDrive` MEANING (easy to invert):** it means the driver sits on the
      RIGHT of the CAR (right-hand-drive vehicle), so traffic keeps LEFT. `rightHandDrive=true` →
      drive LEFT; `false` → drive RIGHT. west_coast_usa `false` → drive RIGHT.
    - Per-edge radii: `outRadius` 100%, `inRadius` ~23% overall (~84–100% at junctions, where
      `node.radius` is wrong). Use per-edge radii primary, `node.radius` fallback, then 4.0.
    - `mapmgr.mapData` is **nil for a player car** until the graph loads — call `mapmgr.requestMap()`.
      **Do NOT use `ai.driveInLane`/`ai.setMode`** — `ai.isDriving()` zeroes `wheelFFBForceCoefCurrent`
      (Path A dies). Replicate the lateral offset in our own nav.
33. **`teleport_vehicle` `rot` is 180° off from the reported `heading_deg`** (same family as
    `getDirection()` being 180° off). The default ground-snap teleport (`exact=false`) IGNORES the
    requested yaw and re-aligns to terrain. To land at heading H: `teleport_vehicle(exact=true,
    rot = H + 180)` (mod 360), then confirm with `get_vehicle_state().heading_deg`.

---

## Method notes (reusable)

- `upval` is NOT a VM global (lost on respawn) — define it locally with `debug.getupvalue`.
  Reach `nav`/`cfg` via `upval(autopilotCtl.navStatus,'nav'|'cfg')`, `S` via
  `upval(upval(autopilotCtl.update,'fn'),'S')`, `navStep` via
  `upval(upval(upval(autopilotCtl.update,'fn'),'servoStep'),'navStep')`.
- No-actuation `navStep` test: build a synthetic route by setting `nav.route`/`nav.cumDist`/
  `nav.routeLen`/`nav.idx` DIRECTLY (skip `setRoute`/bake — with `nav.bakeRoute>0` the live lane
  branch is skipped, so a straight synthetic path runs pure look-ahead with no mapmgr).
  Snapshot+restore `nav`/`cfg.maxWheelAngle`/`S.ref` so the live route + slider survive the test.
- Tune via `menuSync(false)` + `tune()` (NEVER write menu records); ≥16 edges/set, rank on MAX
  settle; at speed use amp ≤0.20 and check the FFB gate first (`ffbGateReason`).

## Key files (mod root `mods/unpacked/autopilot_probe/`)

- `README.md` — control laws, equations, algorithms.
- `lua/vehicle/controller/autopilot/autopilot.lua` — servo + navigation (bake, navStep, console).
- `lua/vehicle/controller/autopilot/routeBuilder.lua` — offline route bake (port of `generate_route.py`).
- `generate_route.py` — offline reference implementation, kept in sync with `routeBuilder.lua`.
- `lua/ge/extensions/autopilotNav.lua` — GE route watcher (push/toggleDrive/requestRoute).
- `scripts/autopilot_probe/modScript.lua` — startup entry (`_G.autopilotToggle`).
- `lua/ge/extensions/core/input/actions/autopilot.json` + `settings/inputmaps/keyboard_autopilot.json` — keybind U.
- `vehicles/common/autopilot.jbeam` — the part (slot `licenseplate_design_2_1`, part `autopilot_unit`).
- `ref/` — offline data exports + column dictionary (`export_README.md`).
