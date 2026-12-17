# HANDOVER — BeamNG autopilot mod

**Status (2026-12-17, session 8 — lane keeping implemented + iterated; ONE OPEN BUG — ENDED, BeamNG left running):** Added **lane keeping** (offset the look-ahead target sideways off the centreline into a lane, using the game's own nav graph `mapmgr.mapData` the way the AI's `driveInLane` does — see §0.32). Commits: `015cf39` (lane keeping + turn-aware selection), `f9169d2` (one-way roads pick the TURN-side lane; `upcomingTurn` first-corner scan; speed-aware window). `rightHandDrive=false` on west_coast_usa → **drive on the RIGHT** (gotcha §0.32). Tunables in `navStatus`/`navTune`: `laneFollow`(1/0), `laneSide`(0=auto,±1), `laneTurnAhead`(30), `laneTurnTime`(3), `laneTurnMinRad`(0.20), `laneOffsetMax`(4).

**OPEN BUG (next session's task):** approaching a **left corner at ~70 km/h** on a one-way `++` road, the car stays in the **right** lane until ~the corner — too late to make the turn. Repro: etkr id 88746, west_coast_usa. The exact route is saved to **`ref/route_capture_2026-12-17.csv`** (45 pts) so `computeLaneScalar`/`upcomingTurn` can be replayed offline WITHOUT re-driving. **Answer to "is planning ahead impossible with this info?": NO** — the data is sufficient (full route polyline + graph `lanes`/`radius` + `rightHandDrive`). It is a CONTROL problem, not an information limit. Leading hypotheses (UNVERIFIED — replay the saved route to confirm before changing code):
  1. **Pure-pursuit look-ahead too short to pre-position.** `la = lookaheadBase(5) + lookaheadGain(1)*speed ≈ 24 m` at 70 km/h. The lane offset is applied ONLY to the look-ahead point, so the car converges to the offset path with lag → the lateral move starts too late even when the corner is detected early. A 90° lane change needs far more lead than 24 m.
  2. **Offset applied at the look-ahead point, not upstream.** Better: pre-position by BLENDING the lane offset into the path over a MERGE ZONE upstream of the corner (start offsetting when the corner is X m ahead, ramp the offset), so the car is already in the target lane before the corner — not just steering toward an offset point 24 m ahead.
  3. **`upcomingTurn` sign on a gentle pre-curve.** It returns the FIRST vertex whose cumulative heading change exceeds `laneTurnMinRad`; a gentle curve before the sharp corner could latch the wrong sign. Verify by replay.
  4. Offset recomputed at **1 Hz** (`nav.laneAcc>=1`) = one update per ~19 m at 70 km/h — coarse, probably not the main cause.
  Fix directions to try (verify each against the saved-route replay first): raise `lookaheadGain`/`lookaheadBase` for lane changes; implement upstream merge-zone blending (hypothesis 2, likely the real fix); lower `laneTurnMinRad` / widen window for earlier detection.

**Method notes this session:** `teleport_vehicle` **RESETS the vehicle** (user-confirmed) — it also drops nav (disarmReason=nil, route intact, NOT a regression). Avoid it for nav tests; prefer **live capture while the user drives**, sampling `autopilotCtl.navStatus()` (laneOffset, progress, speed, crossTrack) + `mapmgr.findBestRoad` lanes. **TOKEN CAUTION:** do NOT print a full 45-point replay in one Python call (exhausted the budget this session). Replay in small chunks, or write per-progress rows to a file and read only summary columns (distToCorner, turnSign, laneOffset).

**Status (2026-12-16, session 7 — M6 keybind + crash fix — ENDED, BeamNG left running):** Two things done.
1. **Fixed a fatal once-per-second Lua error.** The controller's 1 Hz route ping `obj:queueGameEngineLua('autopilotNav.requestRoute()')` threw `attempt to index global 'autopilotNav' (a nil value)` whenever the GE extension was not loaded (it is NOT reliably auto-discovered at world init — see new §0.30). The vehicle-side `pcall` cannot guard an error raised LATER in the GE VM, so the guard now lives INSIDE the queued string: it self-heals (`extensions.load('autopilotNav')` if missing) then calls `requestRoute` only if present. Verified: error spam stopped, `errors=0`.
2. **M6 keybind (toggle autodrive).** Default key **U** (rebindable: Options → Controls → "Autopilot: Toggle Autodrive"). One press: route present + not driving → arm servo + drive to destination; driving → stop + disarm; no route → do nothing. Implemented as a native input action + default binding (mod JSON files, NOT a base-inputmap edit) plus a `toggleDrive()` method in BOTH VMs. Decision is authoritative in the vehicle VM (`autopilotCtl.toggleDrive`); the GE (`autopilotNav.toggleDrive`) keeps the route mirror fresh and forwards the press; the action's `onDown` calls the global `autopilotToggle()` (defined in modScript, self-heals the extension). All three cases validated live, and the action+binding are already registered in-session (loader picked up the mod JSON). Files: new `lua/ge/extensions/core/input/actions/autopilot.json`, new `settings/inputmaps/keyboard_autopilot.json`; `autopilot.lua` (+`toggleDrive`, +guarded ping), `autopilotNav.lua` (+`toggleDrive`), `modScript.lua` (+`_G.autopilotToggle`).

**Status (2026-12-16, session 6c — ENDED, BeamNG left running):** Session 6c built the **M5+M6 navigation pipeline** (skipping M4 speed control — the player drives throttle/gear by hand). The car now follows the game's own navigation route on `gridmap_v2`, steering through the existing Path-A torque servo. **Tested working end-to-end** (drives cleanly to a set destination; re-routes when a new destination is set).

**Navigation control law (vehicle VM, `autopilot.lua` NAVIGATION section):** a pure-pursuit look-ahead + heading-error P controller that sets the servo reference `S.ref`, which the existing PID servo (kp50 kd8 ki10 ffbCancel1) turns into wheel torque:
- **Look-ahead point** = a fixed distance ahead of the nearest route point, walked along the route polyline. **Speed-dependent:** `lookahead = lookaheadBase(5 m) + lookaheadGain(1.0 m per m/s) * speed`.
- **Heading error** `err = normalizeAngle(carHeading - targetHeading)`, both in the **`atan2(east, north)`** convention (clockwise from +Y). `carHeading = atan2(fv.x, fv.y)` from `obj:getForwardVector()` — **NOT `obj:getDirection()`, which is 180° off (§0.27)**.
- **Reference** `S.ref = clamp(steerSign(-1) * kpSteer(1.0) * err, ±maxRef(0.5))`, then **first-order low-pass filtered** at `refFilterHz(2 Hz)` (bumpless: filter state initialised to the current wheel on engage).
- **Auto-disarm** (`navDisarm` → `active=false, armed=false, release()`): `arrived` when within `arriveRadius(8 m)` of the final route point; `lost: no route` when the route is cleared; `lost: cross-track N m` when cross-track stays > `lostCrossTrack(150 m)`.

**Route source & cross-VM plumbing:** the game's nav route is `core_groundMarkers.routePlanner.path` (GE), an array of `{distToTarget, pos=vec3, linkCount}` nodes (world x,y; z up, ignored). It is pushed GE→vehicle as a Lua table literal via `veh:queueLuaCommand('autopilotCtl.setRoute({...})')`. **Auto-sync:** the vehicle controller's proven 2 kHz `update` pings the GE once per second (`obj:queueGameEngineLua('autopilotNav.requestRoute()')`); the GE (`lua/ge/extensions/autopilotNav.lua`) hashes the route and re-pushes only on change. (A modScript's `update` and a mid-session-loaded GE extension's `update` are **both never dispatched** — §0.28 — hence the vehicle-driven poll.)

**Files touched this session:** `lua/vehicle/controller/autopilot/autopilot.lua` (new NAVIGATION section + `navStep` call in `servoStep` + 1 Hz GE ping in `updateImpl`); `scripts/autopilot_probe/modScript.lua` (route-push helpers); **new** `lua/ge/extensions/autopilotNav.lua` (the real route watcher). Four nav bugs found and fixed — see §0.26–0.29.

**Console API:** vehicle VM — `autopilotCtl.setRoute({{x,y},...})`, `navigate(true|false)`, `navStatus()`, `navTune(kpSteer, laBase, laGain, maxRef, refFilterHz, arriveRadius)`. GE — `autopilotNav.push()`, `autopilotNav.pushAndEngage()`, `autopilotNav.status()`.

**Live state at end of session 6c:** `gridmap_v2`, ETK 844 id 79228, controller **disarmed / nav inactive**, `errors=0 dead=false`. Servo defaults unchanged from 6b (`kp50 kd8 ki10 intMax8 ffbCancel1 forceMax10 slewMax60 posFilterHz20`). Nav defaults: `kpSteer1.0 laBase5 laGain1 maxRef0.5 steerSign-1 refFilterHz2 arriveRadius8 lostCrossTrack150`.

_(Session 6b, for history: at-speed ±0.20 sweep winner `kp50 kd8 ki10 intMax8`; sine Bode §5.10d bandwidth ≈1.5 Hz; defaults baked. See git log.)_

## NEXT SESSION
- **TOP PRIORITY — lane-keeping OPEN BUG (session 8):** at 70 km/h the car does not move to the turn-side lane until ~the corner (too late). Replay `ref/route_capture_2026-12-17.csv` through `computeLaneScalar`/`upcomingTurn` (in CHUNKS, not one big print) to find the flip distance, then fix per the hypotheses in the session-8 status block (likely: pre-position via upstream merge-zone blending + raise lookahead). Confirm with a live drive capture (user drives, sample navStatus).
- **M6 keybind DONE (session 7):** toggle-autodrive on key U (engage/stop/no-route). Native action `autopilot_toggle` + default binding `keyboard_autopilot.json`; entry global `autopilotToggle()`; vehicle `autopilotCtl.toggleDrive()`; GE `autopilotNav.toggleDrive()`.
- **M0–M3 DONE; M5+M6 navigation pipeline DONE (session 6c)** — car follows the game nav route, re-routes on new destination, auto-disarms on arrival/loss. M4 (speed control) intentionally skipped: the player drives throttle/gear by hand.
- **Nav tuning next:** the look-ahead gain (1.0 m/(m/s)) and `kpSteer` (1.0) are first-pass, not swept. Tune against the §5.10d plant: at higher speed the servo loses authority (§0.17), so expect to raise `laGain`/`laBase` and possibly `maxRef` for fast corners. `refFilterHz` (2 Hz) smooths the reference — lower it if the wheel feels abrupt, raise it if it lags into corners.
- **M4 (optional, deferred):** speed control (throttle/brake via `electrics.values` or the vehicle controller's input path) + gear handling. Acceptance: hold target speed ±2 km/h, stop on demand.
- **M7 safety/arbitration** is the natural next milestone now that the car drives itself: driver-override detection (torque/angle disagreement), e-stop, graceful disengage. The nav already disarms on arrival/loss.
- **`kp50` is near the `$ap_kp` slider ceiling (60).** To push P further at higher speeds, raise both the jbeam `maxDis`/`max` and the `TUNE_MAP` `hi`.
- **Only 60 km/h swept** for the servo. Next servo work: sweep speed (30/60/90/120 km/h) for the optimal-gains-vs-speed curve, and the §5.3.3 disturbance-vs-speed curve (`physF` vs wheel angle per speed bin) with the tap.
- Still open from §5.3: friction split (5), band-split FF (7), sign auto-detect (8).
- **Method reminders:** tune via `menuSync(false)` + `tune()` (NEVER write menu records — §0.11); ≥16 edges/set, rank on MAX settle (§0.24); at speed use amp ≤0.20 and check gates first (§7).

## 0. Gotchas — do not re-derive these

1. **`obj:getName()` does not exist in the vehicle VM on 0.41.** Use `v.data.model` / `obj:getID()`.
2. **`_G.autopilotProbeAck` being nil is NOT evidence the mod is disabled** (that global was removed). The reliable enablement test, in the **vehicle** VM: `pcall(require,'controller/autopilot/autopilot')` → `true` means mounted.
3. **The part index is pure Lua, not native.** `core_vehicle_partmgmt.hasAvailablePart` → `require('jbeam/io')` = `lua/common/jbeam/io.lua`, with Lua-side caches. It scans **only** `ioCtx.preloadedDirs` (ETK: `/vehicles/etk800/`, `/vehicles/common/`) recursively. A jbeam at top-level `/vehicles/` is **never scanned, restart or not**. Re-index recipe: §3.
4. **`metrics().roadF` and the CSV `roadF` column are 0 while the servo is DISARMED** — `roadFF()` only runs on the servo paths (closed-loop / `seq` / `tauStep`). While disarmed `S.force = 0`, so **`hydros.forceAtDriver` IS the car's reaction**; read that instead.
5. **Steering hydro `bcid` changes on every respawn** (was 3966/3967, now 4120/4121). Never hardcode beam ids; select by `h.inputSource == "steering_input"`.
6. **Traffic AI is harmless.** `coefCurrent` stayed at 300 with traffic around; only the *player's* `ai.isDriving()` zeroes it. Relevant to M4.
7. **VLUA `log()` output is NOT reachable through `console_logs`** (verified 2026-12-15: `log('I','autopilot',...)` from the vehicle VM appears in neither the `buffer` nor the `file` source, and `tag='autopilot'` matches nothing). The controller's log-once error report and the slider-change lines are therefore invisible to MCP — read them from state instead: `metrics()` carries `errors/lastError`, and now `sliderChanges/lastSliderChange`. `print()` from `vehicle_lua_eval` does come back in the eval's `output`.
8. **A jbeam `variables` row with an empty `unit` comes back as `unit="%"`** and the engine then invents a display range (`$ap_kp` 0..60 came back as `minDis=-100, maxDis=100, stepDis=1`). Fix: pass a real unit string (arbitrary labels pass through verbatim — `F/L`, `F/L/s`, `F/L*s`, `F`, `Hz` all worked) **and** pin the display with a 10th options-dict element `{"minDis":..,"maxDis":..,"stepDis":..}`. Keep the 9-column header; the dict is an extra unnamed element (stock atv format). `stepDis` also sets the record's `.step`.
9. **The engine DOES resolve `$var` references inside a controller-named jbeam section.** `"autopilot": {"kp":"$ap_kp", ...}` arrived in `init(data)` as **numbers**, so `controller.lua:499`'s merge gives spawn-time values for free. The controller's slider poll (§5.2) is what makes them *live* afterwards.
10. **`set_config` respawn does not always keep position.** Two M2c respawns relocated the ETK from (-521, 904) to the gridmap default spawn (-190, 720) and left it rolling (~11 km/h). Plan for it before any measurement run; `teleport_vehicle` afterwards if placement matters.
11. **Writing a tuning-variable record — from the UI *or* from Lua — COMMITS VEHICLE CONFIG, and a config commit RESPAWNS THE VEHICLE.** Evidence: every `v.data.variables[...].val = x` write was followed by a fresh controller instance (`sliderChanges=0`, `lastSliderChange=nil`, `simTime` restarted) and by the engine re-applying config values (a `forceMax` I had set to 10 through the poll came back as the jbeam default 3 mid-run). **Doing that from inside the physics step is fatal:** the square-run auto-stop wrote `$ap_pid` at physics rate → three `E onSpawnError: Error 0 spawning vehicle "etk800"` → **full game crash** (2026-12-16). HARD RULE now in the code: menu records are **READ-ONLY** to the controller; `tune()` no longer mirrors into them; the switch is an edge trigger that never writes back. For console gain sweeps use `M.menuSync(false)` to pause the poll instead of writing records. Never touch a slider during a measurement run (respawn resets velocity/damage/wheel/integral/metrics and stops `record()`).
12. **The sim appears to pause while the tuning menu is open** — controller `simTime` advanced only a few seconds across a long menu interaction (inferred, not measured directly). Relevant to any timed run.
13. **0.41 has NO boolean tuning-variable type.** Probed live by installing candidate rows: `toggle`, `bool`, `boolean`, `switch`, `checkbox`, `onoff` are all **silently dropped** (never appear in `v.data.variables`, no parse error, and the rest of the section still loads). Only `"range"` registers. A switch must be a range pinned to two stops: `0..100` with `{"stepDis":100}`.
14. **`Ctrl+R` / `reset_vehicle(mode="spawn")` do NOT reload controller Lua.** Proof: after a Ctrl+R the new `metrics()` fields were absent while the old instance kept running. Only a **part re-apply** (`set_config` with the part) reloads the Lua — pass `"vars": {...}` in the same call to preserve the player's tuning values across it (verified: kp 40 / kd 10 / ki 20 / filt 20 survived).
15. **The real FFB gate is `FFBID >= 0 and playerInfo.anyPlayerSeated`** (`hydros.lua:212`), and the SAME condition gates the wheel→road passthrough (`hydros.lua:304`). While it is closed, `hydros.forceAtDriver` **and** `input.state.steering.val` both sit at exactly `0.0000` even though `curForceLimit=10`, `coefCurrent=30` and `realdt=0.017` all look healthy — **that is the §5.4 "dead seam" signature, now explained.** `FFBID` is a local, readable via `hydros.getFFBID()` (`hydros.lua:787`); it is `-1` during/after a respawn until the wheel driver re-registers (`:517`, `:592`, re-set at `:529`). `playerInfo` is a VLUA global: `{anyPlayerSeated, firstPlayerSeated, seatedPlayers}`. The controller now checks both in `ffbGateReason()` and refuses to run `seq`/`tauStep`/closed-loop against a closed gate.
16. **`guarded()`'s error path called `release()` before it was in scope** — the local was declared *after* `guarded`, so the call compiled as a global lookup and `_G.release` is nil in the vehicle VM. Verified in a VM sandbox: the handler itself threw `attempt to call global 'release'`, and since `vehicle_main.lua:78` calls `controller.update(dtPhys)` with **no pcall**, that would tear the vehicle down — the exact failure the guard exists to prevent. Fixed: `local release` forward-declared **above** `guarded()`, and the definition is now an **assignment** (`release = function()`), because `local function release()` later would *shadow* the upvalue and leave it nil (also verified). Check `debug.getupvalue(autopilotCtl.update, i)` shows `release` as a function upvalue after any refactor.
17. **Two deliberate safety margins were REMOVED on 2026-12-16 at the player's request — do not "restore" them without asking.** (a) **`headroom = 1.0`** (was 0.70): the servo may command up to the full `curForceLimit`. Because `forceAtDriver` is one signal on one rotor, saturating the game's clamp also clips the driver's own `12*wheelDispl` contribution, so **driver override weakens exactly when the servo pulls hardest** — the very property Path A exists to preserve. (b) **The test-track speed gate (`trackMaxSpeed = 3 m/s`) is deleted**, so the square wave keeps sweeping at any airspeed and the car steers with it. Physical ceiling for reference: **the old `k(v) = 8.0 + 1.61v` fit and the "untrackable above ~9 km/h at `forceMax=3` / ~34 km/h at `forceMax=10`" figures are STALE and deleted (§4, §0.18) — the qualitative conclusion stands: holding a large angle gets harder with speed and the servo loses authority rather than being clamped.** `ffbCancel` is the real way to keep authority at speed, and §4.5 is the source-verified ceiling chain. Note `headroom` is **file-only** — not a slider and not in `tune()`.
18. **An FFB response-correction curve breaks the `roadFF()` identity.** With `responseCorrected = true` (`hydros.lua:554`, from the FFB device config; curve processed `:143-183`, applied `:235`), `forceAtDriver = getDriverForce(forceAtWheel)` — a **pre-distortion** so the hardware actually outputs `forceAtWheel`. `processResponseCurve` explicitly "removes initial force deadzone" (`:169`). Consequences: (a) `forceAtDriver` is no longer the summing-junction force, so `roadF = forceAtDriver − sign·force` is no longer an identity; (b) **any figure measured as `forceAtDriver` is a driver-space number, not a torque** — that is exactly why §4 is void; (c) `hydros.forceAtDriver` is what is SENT to the driver, not what it outputs. The physics tap (§5.6) reads the pre-correction domain and is immune.
19. **`vehicleFFBForceCoef` is 12 on the ETK and 1.2 on a stock default — do not confuse the two.** `hydros.lua:605`: `vehicleFFBForceCoef = v.data.input.FFBcoef * 1.2`; the ETK has `FFBcoef = 10` → **12**, stock `FFBcoef = 1.0` → **1.2**. An old code comment wrote the junction as `coefCurrent*(12*wheelDispl + ext)`: numerically right **for this car only**, wrong as a factored form. Confirmed live from the tap: `metrics().tapKveh = 12`. `tapKveh()` mirrors the rule dynamically, so the tap follows any car.
20. **A tuning-slider drag respawns the car (§0.11) and then ramps `curForceLimit` back up from 0 at ~1 unit/s (`:391`), so a menu A/B is confounded for the first ~10 s.** For any A/B (e.g. `ffbCancel` 0 vs 1) use `menuSync(false)` + `tune()` from the console: no respawn, no ramp, identical starting state.
21. **`$ap_ffb` is PERCENT (0–100); the controller divides by 100.** Setting the slider to "1" gives `ffbCancel = 0.01`, i.e. nothing. Plumbing verified live: menu 100 → `cfg.ffbCancel = 1.0`.
22. **`coefCurrent` exactly `100` together with `ffbID = -1` means no FFB device reached the vehicle at all.** `100` is the stock default `wheelFFBForceCoef` (`hydros.lua:13`); a real wheel config sets low-speed 30 / at-speed 300 (`:538`, `:550`). If you see 100 and `FFBID = -1`, `onFFBConfigChanged` (`:513-531`) never ran with a steering device — the wheel is not on the input-device layer. Both FFB **and** the wheel->road passthrough are then dead (§0.15), so the car looks completely unresponsive and the servo reports `ceiling = 0`. **This is not a mod fault** (the mod only reads `hydros.testHook` and writes `setExternalForce`; it never touches device registration). Observed 2026-12-16: the player restarted into `smallgrid` and got exactly this state ("FFB is gone and controls aren't responding"), then BeamNG crashed; after a second restart `ffbID = 0`, `curForceLimit = 10`, `coefCurrent = 31.7` and everything worked. **Check `ffbID` / `coefCurrent` before debugging anything else.**
23. **`roadF` and `physF` can differ by up to ~1.3 in the CSV while agreeing to RMS 0.023 — that is sampling phase, not a bug.** The recorder runs at 50 Hz and the servo/tap fold at 100 Hz, so at the fast square-wave edges the two columns are not the same instant. Judge the tap by **RMS**, never by max. (Checked by lagging the columns: RMS 0.023 at lag 0, rising to 0.22 at lag 3 — so `roadF` really is the tap value.)
24. **Short test segments give contradictory results — use >= 16 reference edges (>= 40 s at 0.2 Hz) per gain set, and rank on the MAX settle, not the median.** A 14 s confirmation run (3 edges) measured settle 2.28 s for gains that measured 0.54 s over 16 edges. The integral's tail risk only appears in the tail.
25. **0.41 DOES have internal FFB damping — it is NOT just the `FFBsmooth` low-pass.** `hydros.lua:237-257` adds a virtual mass-spring-damper force `Dcoef*min(5, 2*sqrt(sM*sK))*wheelDelta/dt` (`:253`) to `forceAtDriver` (`:257`), where `sM`/`sK` are line-fits (`FDmodel`/`Eqmodel`, `:56-57`) of the live FFB signal and the cap `wheelFFBDampCoefLimit = 5` is a hardcoded file-local (`:21`) with NO menu slider. **Confirmed empirically 2026-12-16: with the front wheels jacked into the air (road torque = 0) the wheel still resists being turned** — that drag is this damper, not the road. Consequence: `ffbCancel`/`ffbCancelIdle` remove the *road reaction* but NOT this damper, so a fully-cancelled wheel is still not limp, and the square-wave response is speed-dependent partly because `sK` is fit from the (speed-inflated) `forceAtDriver`. Also: the `ffbSpeedFast = 1.389 m/s` step (`coefCurrent` 30→300) is the game's **"Reduce strength while parked (and at slow speed)"** FFB option (`wheelFFBForceCoefLowSpeed` → `wheelFFBForceCoef`), not a mod artifact.

26. **LuaJIT `math.atan` is SINGLE-ARGUMENT — the second argument is silently ignored.** `math.atan(dx, dy)` returns `atan(dx)`, NOT `atan2(dx,dy)`; the `dy` is dropped with no error. This produced a garbage target heading and made the car steer at a fixed wrong direction. **Always use `math.atan2(y, x)`** (it exists on 0.41). Verified live: `math.atan(-7.72,-10.99) = -1.44` (wrong) vs `math.atan2(-7.72,-10.99) = -2.53` (right).
27. **`obj:getDirection()` is 180° off from the vehicle's forward heading.** It returns `atan2(-fv.x, -fv.y)`, i.e. the REVERSE of the forward vector. Measured live: forward vector `(0.010, 0.530)` (north) but `getDirection() = 3.12` (south). For a heading that matches `atan2(east, north)`, compute it from the forward vector: `carHeading = math.atan2(fv.x, fv.y)` where `fv = obj:getForwardVector()`. Using `getDirection()` made the controller think a north-facing car was facing south, so it never turned toward a southern target.
28. **Neither a `scripts/<mod>/modScript.lua` `update()` nor a mid-session-loaded GE extension's `update()` is dispatched by the engine.** A modScript is a startup entry point only. A real GE extension (`lua/ge/extensions/<name>.lua`) loaded via `extensions.load()` after the level is running is registered in `extensions.<name>` but is NOT added to the engine's cached `luaExtensionFuncs['update']` dispatch list (built at world-init); instrumented counters stayed at 0 even after `extensions.hookUpdate('update')`. **Reliable cross-VM poll: drive it from the vehicle controller's proven 2 kHz `update` via `obj:queueGameEngineLua('autopilotNav.requestRoute()')`** (the GE side then `queueLuaCommand`s the route back). The GE extension still auto-loads and its `update` runs on a fresh level load, but do not rely on it mid-session.
29. **Navigation heading→steering sign is INVERTED relative to the servo's `cfg.sign`.** With `err = carHeading - targetHeading` (clockwise-positive) and the BeamNG convention that a **positive `S.ref` drives the wheel to a NEGATIVE `electrics.values.steering` (a RIGHT steer)**, negative feedback requires `steerSign = -1` (`ref = steerSign * kpSteer * err`). With `+1` the loop is positive feedback: the car sways/diverges and the wheel slams to a limit. This is a SEPARATE sign from the servo's internal `cfg.sign = -1` (which maps torque→wheel); do not conflate them. Verified live: `err=+0.83` must give `ref=-0.5` (left steer), confirmed `negFeedback=true` and the wheel converges and holds.

30. **`obj:queueGameEngineLua('<expr>')` runs `<expr>` in the GE VM with NO pcall — a nil global there is a FATAL LUA ERROR, and it repeats at the call rate.** The controller's 1 Hz route ping indexed `autopilotNav` which was not loaded this session (west_coast_usa) → `*** FATAL LUA ERROR: attempt to index global 'autopilotNav' (a nil value)` once per second. The vehicle-side `pcall(function() obj:queueGameEngineLua(...) end)` does NOT help: it only guards the queueing call, not the error raised later when the string runs in the GE VM. FIX (now in code): put the guard INSIDE the queued string — `if not autopilotNav then pcall(function() extensions.load("autopilotNav") end) end; if autopilotNav and autopilotNav.requestRoute then autopilotNav.requestRoute() end`. Also: `extensions.load(name)` is CACHED — re-calling it on an already-loaded extension does NOT re-run the file (same table, new functions absent). To hot-reload a GE extension mid-session: `package.loaded['autopilotNav']=nil; _G.autopilotNav=require('autopilotNav')` (require path == the extension's `__extensionPath__`, here just `autopilotNav`).

31. **Route tracking MUST be 3D, and z MUST be carried through the GE→vehicle serialization.** The nav route nodes (`core_groundMarkers.routePlanner.path[i].pos`) are vec3 with a real z (verified: a west_coast_usa route spanned 33 m of height). The original pipeline serialized only `{x,y}` and `nearestOnRoute` used 2D distance, so on a route that crosses itself in 2D (corkscrew ramp, bridge, multi-level) a segment passing above/below the car at the same x,y was "nearest" → `progress` jumped forward and the look-ahead aimed straight across the gap ("skips the spiral and cuts across"). FIX: serialize `{x,y,z}` (autopilotNav.lua + modScript.lua), store z in `nav.route`, and make `buildCumDist`/`nearestOnRoute` use 3D distance (`segDist3D`). Proven numerically: at a point 5 m cross-track of its own road with a bridge chord 12 m above passing within ~0 m in 2D, the 2D metric jumped progress +149 m (the skip); the 3D metric stayed on the correct segment (crossTrack 5 m). Heading/look-ahead stay 2D (z is irrelevant to steering); z is used ONLY for nearest-point disambiguation and arc length. LIMITATION: a FLAT self-crossing (same z) is not disambiguated by this — only the monotone forward window protects it.

32. **How BeamNG's AI keeps to the correct lane (investigated 2026-12-16, source + live).** Our autopilot follows `core_groundMarkers.routePlanner.path` = the road **centerline** with zero lateral offset, so it drives mid-road. The AI instead offsets into the correct lane. Mechanism (files `lua/vehicle/ai.lua`, `lua/vehicle/mapmgr.lua`):
  - **Nav graph** `mapmgr.mapData` = `{graph, positions, radius, edgeList, edgeListCount}`. Nodes are road arrows with a `radius` (≈ road half-width, ~4 m on WCU). Edge `mapData.graph[a][b]` fields: `lanes, oneWay, inNode, outNode, inPos, inRadius, outRadius, len, drivability, gated, speedLimit, eId`.
  - **Lane model** `ai.getEdgeLaneConfig(from,to)` (ai.lua:1155): returns a `lanes` STRING where `+` = a lane flowing in the travel direction (correct side) and `-` = oncoming. If the edge has no `.lanes`, it is synthesized: oneWay → all `+`; two-way → `numOfLanesFromRadius(radius)` lanes per side, ordered by `mapmgr.rules.rightHandDrive` (RHD: `+` first). Flipped by `flipLanes` when travelling against the edge `inNode`.
  - **`driveInLane='on'`** (ai.lua driveUsingPath doc): (a) pathfinding traverses roads in the legal direction, (b) the car is offset laterally into the correct lane. `roadNaturalContinuation` (ai.lua:1178) uses `numOfLanesInDirection(lanes,'+')` + flow to keep lane continuity at junctions.
  - **`mapmgr.rules.rightHandDrive` MEANING (gotcha — easy to invert):** it means the driver sits on the RIGHT of the CAR (right-hand-drive vehicle), so traffic keeps to the LEFT of the road. Therefore `rightHandDrive=true` → drive on the LEFT; `rightHandDrive=false` → drive on the RIGHT. west_coast_usa has `rightHandDrive=false` → cars drive on the RIGHT. Cross-check: `getEdgeLaneConfig` synthesizes `lanes = "-".."+"` for `rightHandDrive=false` (the travel-direction `+` lanes on the right). Our lane code: `correctSign = rhs and -1 or 1` (toward the geometric-right normal `(Ty,-Tx)`).
  - **The lateral offset itself** (`ai.laneChange`, ai.lua:1068): each plan waypoint `pos = posOrig + normal * lateralXnorm`, clamped to `[laneLimLeft, laneLimRight]` (lane bounds set by `openLaneToLaneRange`). `lateralXnorm` is the normalized lateral position; the correct-lane value places the car in the first `+` lane (offset ≈ half a lane-width from the centerline toward the correct side; lane width ≈ road width / laneCount).
  - **Which road we are on**: `mapmgr.findBestRoad(pos, dir)` (mapmgr.lua:271) picks the edge by position + direction alignment (dot with edge dir; `abs` for two-way; `gated` penalty), fallback `findClosestRoad`.
  - **Feasibility for us**: `mapmgr.mapData` is **nil for a player car** until the graph is loaded — call `mapmgr.requestMap()` (queues GE `map.request(id,serial)`; the graph round-trips back and `mapmgr.mapData` becomes a table). Then `findBestRoad` + `edge.lanes` + `radius` are readable from our controller (verified live: edge `DR736_7→parking_lot_RT`, lanes `-+`, radius ~3.9/4.0 m, 2-lane two-way). **Do NOT use `ai.driveInLane`/`ai.setMode`** — the AI injects steering into the input pipeline and `ai.isDriving()` zeroes `wheelFFBForceCoefCurrent` (Path A dies). Replicate the lateral offset in our own nav instead.
  - **Lane SELECTION gotcha (fixed 2026-12-17): one-way roads need the TURN-side lane, not the correct-side curb.** `edge.lanes="++"` (oneWay=true) has NO oncoming lanes — both lanes are legal — so the correct-side (`correctSign`) curb is wrong for a turn: a left turn needs the LEFT lane. Our `computeLaneScalar` now counts `ourLanes`/`theirLanes` from the oriented lanes string: if `theirLanes<=0` (one-way) pick the lane on the `turnSign` side; else (two-way) hug the correct-side curb when straight/turning-to-our-side and pull to the inner lane when turning across. Verified live: one-way `++` edge with a left corner ahead → `laneOffset=-1.57` (left lane), was stuck at +1.88 (right) before.
  - **Turn-detection gotcha: compare the FIRST corner ahead, not the window's two endpoint tangents.** Diffing tangent(progress) vs tangent(progress+ahead) CANCELS to ~0 when a whole turn sits inside the window (both endpoints straight). `upcomingTurn` instead walks route vertices forward and returns the direction of the first vertex whose cumulative heading change exceeds `laneTurnMinRad`. Window is speed-aware: `ahead = max(laneTurnAhead(30), speed*laneTurnTime(3))` so it pre-positions in time.

33. **Lane keeping is implemented but has an OPEN late-lane-change bug (session 8).** `computeLaneScalar` (autopilot.lua) offsets the look-ahead target into a lane from `mapmgr.mapData` (lanes string + radius + `rightHandDrive`); `upcomingTurn` scans route vertices for the first corner within `ahead = max(laneTurnAhead, speed*laneTurnTime)`. One-way edges (`theirLanes<=0`) pick the TURN-side lane; two-way hug the curb / pull inner. **Bug:** at 70 km/h the lane change happens too late. Root cause is CONTROL not DATA: the offset is applied only at the pure-pursuit look-ahead point (`la≈24 m` at 70 km/h), so the car lags the lane change. Fix = pre-position upstream (blend the offset over a merge zone before the corner) and/or raise lookahead. Route for offline replay: `ref/route_capture_2026-12-17.csv`. `teleport_vehicle` resets the vehicle and drops nav (not a regression) — use live drive capture instead.

## 1. Goal and architecture

An **autopilot controller installed as a part** that steers by applying **torque to the physical steering wheel** through the game's own force-feedback path, so a force-feedback wheel visibly turns and the driver can override it.

**Path A (mechanical)** — the user's choice. Never override the steering input: the servo's torque moves the real wheel, and the driver's wheel position drives the car exactly as a human's would.

Key correction (do not re-derive): the road wheels do **not** mechanically follow the physical wheel. The steering beam target (`h.state`) tracks the *commanded* signal; physical beam deformation enters only as the **feedback term of the FFB force**. So Path A = passthrough angle + `externalForce` servo, and the wheel must physically move for the car to steer.

## 2. Verified interface contract (0.41; line numbers from `ref/` stock sources)

Cached stock sources: `ref/hydros.lua` (789 ln), `input.lua`, `electrics.lua`, `vehicle_main.lua`, `controller.lua`.

**Actuation seam** — `hydros.setExternalForce(scalar)` → `FFBcalc` (`hydros.lua:211-213`):

```
forceAtWheel = wheelFFBForceCoefCurrent * (vehicleFFBForceCoef * wheelDispl * wheelPowerSteeringCoef + externalForce)
```

then, in order: pre-smoother spike clip at `10·curForceLimit` (= ±100) plus `FFBsmooth` (`:222-223`) → **response correction `getDriverForce()` when `responseCorrected` (`:235`, §0.18)** → soft compression above `0.9·curForceLimit` (`:229-232`) → damping (`:237-257`) → softlock (`:259-269`) → **hard clamp `|forceAtDriver| ≤ curForceLimit` (`:270`)** → `sendForceFeedbackFun(obj, FFBID, forceAtDriver, 0,0,0)` (`:274`), throttled to 200 Hz wall clock (`:227`). Where the authority ceiling really sits: §4.5.

- **Scaling.** `wheelFFBForceCoefCurrent` ≈ **30.0 at parking**, **300 at speed** (threshold `ffbSpeedFast = 1.389 m/s`); measured live through the tap during a parking sweep: 30.0 → 33.5. `vehicleFFBForceCoef = v.data.input.FFBcoef × 1.2` = **12 on the ETK**, 1.2 on a stock default (§0.19). `wheelFFBForceLimit = 10`; `FFmax = 10` is a **file-local constant** (`:8`).
  ⇒ All gains are expressed in **game force units (0–10)** and divided by `coefCurrent` (`applyTau`). A raw `externalForce` of 0.35 is already ≈ full scale at parking and 10× over-scale at speed — this caused the first "wheel shaking" complaint.
- **Sign.** A **positive** `externalForce` drives the wheel to **negative** steering (the FFB number is the road's *reaction* torque). Encoded as `cfg.sign = -1`; should become auto-detected (§5.4).
- **ETK steering hydros.** `inputSource = "steering_input"`, `inputFactor ±1`, travel 0.86→1.14 (`multIn/Out = 0.14`), `inRate = outRate = autoCenterRate = 1.25`, `beamSpring = 12 001 000`, `beamDamp = 60`. `v.data.input = { FFBcoef = 10, steeringWheelLock = 510 }`. No `torsionHydros` on this model (others use `obj.getTorsionbarAngle`/`setTorsionbarAngle`).
- **No powertrain steering devices** on the ETK — `hydros` is the only universal path.
- **Rates.** `physicsDt = 0.0005 s` → controller `update` at **2 kHz**; `updateGFX` at frame rate. FFB output to the wheel driver is throttled to **200 Hz wall clock** (`FFBperiod`, `:227`).

**Gates that remove torque authority** (all measured):

| gate | source | effect |
|---|---|---|
| `ai.isDriving()` | `hydros.lua:396` | `wheelFFBForceCoefCurrent = 0` — never let the stock AI drive |
| `FFBID >= 0 and playerInfo.anyPlayerSeated` | `:212`, `:430` | no FFB **and** no wheel→road passthrough. **Stepping out of the car deletes the entire actuation loop** — do not "remove car friction" by unseating |
| `curForceLimit` ramp | `:391` | 0 → 10 at ~1 unit/s after any spawn/reset |
| `getRealdt() > 1/10` | `:290` → `resetFFBSmoother()` `:203-206` | zeroes **both** `FFBsmooth` and `curForceLimitSmoother`. Unfocused/minimized window ⇒ measured `realdt = 0.1003 s`, `curForceLimit = 0.91` (~9% authority) |
| no intact steering hydro | `:401-403` | `curForceLimit = 0` |

**Part → code mechanism.** A jbeam `controller` section makes the vehicle VM `rerequire("controller/" .. fileName)` and call `init(data)`; `update` at physics rate, `updateGFX` at frame rate (`controller.lua:464-530`, `576-589`). Zero nodes/beams ⇒ no physics cost. Duplicate controller **names** are an error; ours must not be `type = "main"`. ETK names to avoid: `vehicleController`, `etk800_navi`, `gauge`, `dualAxisLever`/`hPattern`, `advancedCouplerControl`, `CMU`, `driveModes`, `twoStepLaunch`, `tractionControl`, `yawControl`, `postCrashBrake`, `adaptiveBrakeLights`, `lockRear`, `drivingDynamics/*`.

**Persistence hooks are `serialize()` / `deserialize(data)`** — *not* `onSerialize(writer)`. There is **no** per-controller `destroy()` hook, so file handles must be closed in `reset()`.

**Universal auto-load alternative** (unused): `vehicle_main.lua:327` `extensions.loadModulesInDirectory("lua/vehicle/extensions/auto")` loads every file there into **every** vehicle's VM.

## 3. M1 — resolved (no restart was ever needed)

Two compounding bugs, both invisible to restarts:

1. **File placement.** The part sat at `/vehicles/autopilot.jbeam`, a directory that is never scanned (§0.3). Fixed: the part now lives at `mods/…/vehicles/common/autopilot.jbeam` (VFS `/vehicles/common/autopilot.jbeam`, same directory as the stock plate parts). Root `vehicles/autopilot.jbeam` is a `{}` placeholder.
2. **Controller row convention.** Stock jbeams use header `["fileName"]` **only**; data rows are `["<path under lua/vehicle/controller/>", {"name": "...", ...initData}]` (see `common.zip::vehicles/common/pickup/*`). A `["name","fileName"]` header is ignored → the row parsed as `fileName='autopilot'` (wrong path) → the controller never instantiated.

Current `vehicles/common/autopilot.jbeam`:

```json
{
    "autopilot_unit": {
        "information": { "authors": "you", "name": "Autopilot Steering Unit", "value": 0 },
        "slotType": "licenseplate_design_2_1",
        "controller": [ ["fileName"], ["autopilot/autopilot", {"name": "autopilot"}] ]
    }
}
```

**Runtime re-index after editing the jbeam** (GE VM, verified, no restart):

```lua
local jbeamIO
for i=1,20 do local n,v=debug.getupvalue(core_vehicle_partmgmt.hasAvailablePart,i)
  if not n then break end; if n=='jbeamIO' then jbeamIO=v end end
jbeamIO.onFileChanged('/vehicles/common/autopilot.jbeam','changed') -- clears fileCache entry + jbeamFilenameDirCache
jbeamIO.startLoading(core_vehicle_configTarget.resolveVehicleData().ioCtx.preloadedDirs)
core_vehicle_partmgmt.hasAvailablePart('autopilot_unit')  -- true
```

Install: `set_config({ parts = { licenseplate_design_2_1 = "autopilot_unit" } })` — **respawns the car in place** (velocity/damage reset), which also reloads the controller Lua. Verify in the vehicle VM: `v.data.controller` row `{name='autopilot', fileName='autopilot/autopilot'}`, `controller.getController('autopilot')` is a table, and `autopilotCtl.metrics()` → `ready=true, dead=false, errors=0, cfgProblems={}, dtMin==dtMax==0.0005`.

## 4. Plant measurements (RE-MEASURED 2026-12-16 session 5 — these are the CURRENT valid figures)

Measured **through the physics tap** (§5.6), i.e. at the `hydros.lua:213` summing junction, so they are true game force units and **immune to the G29 response-correction curve** (§0.18). The pre-curve figures that used to be here were deleted on 2026-12-16; superseded artifacts kept for provenance only: `ref/autopilot_log_staircase_2026-12-15.csv`, `ref/autopilot_log_speedsweep_2026-12-15.csv`, `ref/autopilot_log_square_kp60_2026-12-15.csv`, `outputs/roadF_vs_speed_sweep.png`.

### 4.1 Open-loop torque staircase — parking, `smallgrid`, response curve ON

`seq({0.5, 1.0, 1.5, 2.0, 3.0, 4.0}, 1.5 s hold, 1.0 s gap)` game force units, with `ffbCancel=0`, `ki=0`, `slewMax=40`, `forceMax=10`. CSV `outputs/plant_staircase_smallgrid.csv` (1440 rows, `tapN = 20` on every row, `curForceLimit = 10`, `realdt <= 0.017`). Wheel swept 0.002 -> 0.793 norm.

Least-squares on moving samples (`|wheelRate| > 0.03` norm/s, n = 376):

| model | fit | R^2 |
|---|---|---|
| `forceCmd = Fc*sign(rate) + B*rate` | Fc = 0.944, B = 3.51 | 0.168 |
| `forceCmd = Fc*sign(rate) + B*rate + a*physF` | **Fc = 0.583, B = 2.18, a = 1.076** | **0.736** |
| `forceCmd = Fc*sign(rate) + B*rate + I*accel` | I = 0.003 | 0.169 |

- **The road-load term is essential**: dropping `physF` collapses R^2 from 0.74 to 0.17. Any plant model without it is useless.
- **`a = 1.076 ~ 1` independently validates the tap** — the force needed to hold a position equals the measured road term, as the model at `:213` requires.
- **Coulomb break-away is now ~0.6 game force units, not the old ~1.4**: the G29 response-correction curve removed the wheel's force deadzone (`hydros.lua:169`). The wheel visibly moves at `forceCmd = 0.5`.
- **Inertia is negligible** (`I = 0.003`) at these rates — the plant is friction + viscosity + road load, not mass.
- Viscous `B ~ 2.2` units per (norm/s).
- Old reconstruction error re-confirmed on this run: `estF - physF` mean +0.329, p90 1.039, max 1.627.

### 4.2 Disturbance magnitude (what `ffbCancel` has to handle)

Parking, during the 0.2 Hz +-25% square sweep: **`physF` RMS 1.40, p90 1.63, max 2.17** game force units (ceiling 10). So at parking speed the whole disturbance is only ~14% of full-scale FFB — which is why cancellation is hard to *feel* parked (§5.7) even though it measurably improves tracking (§5.8).

**Still missing:** the disturbance-vs-speed curve. The deleted pre-curve `k(v) = 8.0 + 1.61v` fit must be replaced by a tap-based sweep at several airspeeds (§5.3.3). Do not size `intMax` or any speed schedule from the old numbers.

### 4.5 Actuation authority ceiling (2026-12-16, source-verified — replaces the old "game compression" story)

`externalForce` itself is **unbounded**, but the ceiling is applied to the **SUM**, after the addition, and **there is no path around `:270`**:

| stage | line | bound |
|---|---|---|
| sum | `:213` | `forceAtWheel = coefCurrent·(kveh·Δ·kps + externalForce)` — **additive**, nothing is replaced |
| pre-smoother clip | `:222` | `±10·curForceLimit` = ±100 |
| response correction | `:235` | nonlinear remap when enabled (§0.18) |
| compression | `:229-232` | knee `pL = 0.9·curForceLimit`; **identity below the knee**. Evaluated at `cfl=10`: in 7→7.000, 9→9.000, 11→9.667, 20→9.917, 100→9.989 |
| hard clamp | `:270` | `\|forceAtDriver\| ≤ curForceLimit ≤ wheelFFBForceLimit = FFmax = 10` |

- `FFmax = 10` is a **file-local constant** (`:8`). `wheelFFBForceLimit` can only be scaled **down** (`:543`: `FFmax·clamp(torqueDesired/torqueCurrent, 0.1, 1)` — the game de-rates when the hardware cannot deliver the requested torque).
- **CORRECTION to the old §4.1 / §5.5 claim** that "the game compresses the commanded force" (commanded 3.0 → 1.7; commanded 7.0 → 5.1–5.8): compression is provably the identity below `0.9·cfl`, and **no recorded run ever reached the knee or the clamp** — max `|forceAtDriver|` in any saved CSV is 7.601 with `curForceLimit = 10`, and **0 samples in any file exceeded `0.9·cfl`**. The deficit was the **opposing road term inside the same sum**, not clipping. We have never been authority-limited in any recorded test — we have been **load**-limited.
- **Consequence:** commanding more than 10 game units of `externalForce` is pointless — the servo's ceiling is by definition the wheel's full FFB torque. A driver overpowering the wheel with his hands is a **different mechanism**: his hands act on the rotor and enter through wheel position → hydro deflection → the physics term, which is spring-like in Δ, not a fixed disturbance.
- **Levers that actually raise authority:** `ffbCancel` (reallocates the whole ±`curForceLimit` budget — the real one), `forceMax` (slider, hard-clamped to 10 in `TUNE_MAP` = `FFmax`), vehicle-side `v.data.input.FFBcoef` / `wheelPowerSteeringCoef`. **Not** `wheelFFBForceCoefCurrent`: it multiplies *both* terms and the clamp comes after, so it is a pure output gain (and `applyTau` divides it out anyway).
- **Untested idea:** `hydros.wheelFFBForceLimit` is a public field; raising it *after* FFB registration (`:534` resets it to `FFmax` on every config) might let `:270` pass a larger number to `sendForceFeedback`. Only meaningful if in-game FFB strength / profiler gain is below max.
- **Saturation costs driver authority:** at `headroom = 1.0` we can pin the clamp, and while pinned the driver's own contribution is clipped (§0.17a).
- **`ffbCancel` is not free at low `forceMax`:** the feedforward competes for the same budget. With `forceMax = 3` and a road term ≥ 3, `ffbCancel = 1` saturates on `ff` alone, the PID contributes nothing, and anti-windup freezes the integrator — i.e. **raise `forceMax` before raising `ffbCancel`**.

## 5. M2c — native tuning sliders (DONE 2026-12-15)

User decision: the gains must be per-vehicle, player-adjustable sliders, not MCP-only `tune()` calls.

### 5.1 What actually needs a slider

- **Per-vehicle:** `kp`, `kd`, `ki`, the Coulomb/friction level, `posFilterHz`/`rateLimit`.
- **Already model-agnostic, no calibration:** the `roadFF()` feedforward (it *measures* the reaction every step — the fitted k(v) is diagnostic only, the controller never uses it); the `coefCurrent` division (absorbs both the 30→300 speed change and each car's `v.data.input.FFBcoef`); angle normalization (`steeringWheelLock` read at init).
- **Per wheel hardware, not per car:** `forceMax`, `headroom`, `slewMax` (they describe the G29's ~2 Nm). A slider is fine for dev; they belong in a user/global setting in M6.

### 5.2a The jbeam `variables` mechanism (reference)

Reference: `content/vehicles/atv.zip :: vehicles/atv/4x4/atv_tires_4x4_F.jbeam`. There is **no** `tuning` or `varspec` section in 0.41 stock jbeams — the section is called `variables`:

```json
"variables": [
    ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
    ["$tirepressure_F", "range", "psi", "Wheels", 1, 0, 3, "Tire Pressure", "Relative to atmospheric pressure", {"subCategory":"Front"}]
]
```

Live values: `v.data.variables['$tirepressure_F']` → `{ val, min, max, step, default, unit, category, title, description, type="range", subCategory, minDis/maxDis/stepDis }`. `.pc` files set them via `"vars": { "$name": value }` (see `etk800.zip :: vehicles/etk800/858_drift_M.pc`).

### 5.2b The installed sliders (verified 2026-12-15, session 2)

Mechanism (confirmed against the live 0.41 session): a part jbeam's **`variables`** section puts knobs into the per-vehicle **TUNING MENU**; the engine keeps the live value in `v.data.variables[<name>] = {val, min, max, step, default, unit, category, title, description, type="range", minDis, maxDis, stepDis}`. `.pc` files set them with `"vars": {"$ap_kp": 20}`.

**Installed in `vehicles/common/autopilot.jbeam`** — 9 sliders + 1 two-stop switch, category `Autopilot`, all with explicit units and pinned display ranges (gotcha §0.8). **Defaults re-baked to the §5.8 winner in session 6 (§5.3.9)**; the pre-bake values are in parentheses:

| slider | cfg key | default | range | unit |
|---|---|---|---|---|
| `$ap_kp` | `kp` | **45** (was 12) | 0–60 | `F/L` |
| `$ap_kd` | `kd` | **8** (was 1.5) | 0–10 | `F/L/s` |
| `$ap_ki` | `ki` | 0 | 0–20 | `F/L*s` |
| `$ap_imax` | `intMax` | **3** (was 1.5) | 0–10 | `F` |
| `$ap_ffb` | `ffbCancel` | **100** (was 0) | 0–100 | `%` (menu is percent; controller divides by 100) |
| `$ap_ffbi` | `ffbCancelIdle` | **0** — NEW (servo-OFF road-feel scale, §5.9) | 0–100 | `%` (menu is percent; controller divides by 100) |
| `$ap_fmax` | `forceMax` | **10** (was 3) | 0–10 | `F` |
| `$ap_filt` | `posFilterHz` | **20** (was 8) | 1–30 | `Hz` |
| `$ap_slew` | `slewMax` | **60** — NEW (file default was 12) | 1–150 | `F/s` |

Plus the mapping section `"autopilot": {"kp":"$ap_kp", ...}` — the engine resolves those refs to numbers before `init(data)` (gotcha §0.9), so spawn-time values arrive for free.

**Controller side (`autopilot.lua`):** `TUNE_MAP` (var → cfg key, with **engineering** lo/hi clamps independent of the menu range) + `syncTuning()`, polled at the new cfg key **`tuneSyncHz = 5`** from `updateImpl`, and called once in `init()`. `varRecord()` is defensive (`v.data.variables` may be nil mid-reload) and the poll runs inside its own `pcall` (`syncTuningSafe`) so a transient nil **cannot** trip the `update()` guard and disarm the servo — the sliders are a convenience, the gains are the safety-critical part. New helpers: `autopilotCtl.sliders()` (menu value vs live cfg per var, plus min/max/step/default and `missing[]`) and `metrics().sliderChanges / .lastSliderChange` (the trail, because VLUA logs are unreachable — §0.7).

**Verified in-session (all after a re-index + `set_config` respawn, no further respawn between write and effect):**
- All 7 records present, `category="Autopilot"`, `minDis/maxDis/stepDis` exactly as declared, custom units verbatim, no jbeam parse errors.
- Spawn: menu defaults → `cfg` (12/1.5/0/1.5/0/3/8), `errors=0`, `cfgProblems={}`.
- **Programmatic writes reached `cfg` within one 5 Hz tick** (`$ap_kp.val=27.5`, `$ap_filt.val=12` → `cfg` matched; `sliderChanges=4`, `lastSliderChange={var='$ap_fmax', from=10, to=3}`). ⚠ **Reinterpreted in session 3:** those writes also commit vehicle config, so a respawn usually follows (§0.11). Treat "poll adopted it" as proof the *read* path works, not as a safe live-tuning mechanism.
- ~~`tune()` mirrors into the menu records~~ — **REMOVED in session 3.** That mirroring wrote records (see §0.11). `tune()` now edits the live `cfg` only and returns `sliderOwned` + `menuSyncPaused`; use `M.menuSync(false)` to keep console gains from being re-pulled.
- **Extremes are safe:** every slider at its max/min (`kp=60 kd=10 ki=20 intMax=10 ffb=100% fmax=10 filt=1Hz`) left `cfgProblems={}`, `dead=false`, `errors=0`, and the effective ceiling stayed `7` = `curForceLimit 10 × headroom 0.7` even with `forceMax=10` (**that ceiling reflects the pre-session-3 build; `headroom` is 1.0 now, so it is 10 — confirmed live in session 4**). Torque output stayed 0 while disarmed (`forceCmd=forceExt=0`).
- **Real player drag verified end-to-end:** dragging *Steering P Gain* 12→60 in the tuning menu landed in the servo (`$ap_kp.val=60` → `cfg.kp=60`), and an earlier *Max Wheel Force* drag to 10 persisted into the next respawn. The drag also **respawned the car** (gotcha §0.11), which is why the values arrived via `init()` and the poll counters stayed at 0.
- Vehicle survived every respawn; no `onSpawnError`; damage 0.

**Design note.** Because the UI path respawns, the poll is not the primary delivery mechanism for a player — it is (a) a safety net if a future UI path writes the record without a respawn, and (b) the live-tuning path for MCP/automated sweeps. Both are covered; keep `tuneSyncHz >= 1`.

**Not done from §5.1:** there is still **no Coulomb/friction compensation term** in the servo law, so it has no slider. `kff`, `headroom`, `deadband`, `rateLimit` remain file/console-only. (`slewMax` gained `$ap_slew` in session 6.)

### 5.3 Queued (in order)

0. ~~confirm the current file loaded~~ **DONE.** Session 4: `ceiling` had no 0.7 factor, `trackDur = 0`, sweep indefinite. Session 5: **`cfg.roadFSrc = 1` confirmed live** (the key does not exist in the older build, so its presence proves the build).
1. ~~`ffbCancel` A/B~~ **DONE session 5 (§5.8)** — validated: 4.6x faster settle, 7x smaller steady-state error at identical gains.
2. ~~closed-loop tuning~~ **DONE session 5 (§5.8)** — winner `kp=45 kd=8 ki=0 intMax=3 ffbCancel=1 forceMax=10 slewMax=60 posFilterHz=20`.
3. **Re-measure the disturbance vs speed with the tap** — replaces the deleted `k(v)` fit (§4.2). Needs the car driven: run the square sweep (or `hold()`) at 5-8 airspeeds and regress `physF` against wheel angle per speed bin.
4. ~~Verify the §5.8 winner AT SPEED~~ **DONE (session 6, §5.10)** — at 60 km/h the parked winner is NOT optimal: the disturbance is ~2.4x bigger (`physF` rms 3.4 vs 1.4), so **more P gain wins**. Best at-speed set found: **`kp60 kd8 ki1.5 intMax3`** (balanced) or `kp60 kd8 ki0` (fastest transient). `kp60` is the slider ceiling.
5. **Parking friction split** — partially answered by §4.1 (total Coulomb ~0.6 after the response curve). A clean `seq` at `ffbCancel=0` vs `1` still separates ETK share (`physF`, exact) from wheel-hardware share (the residue).
6. **`kff` (reference-rate feed-forward)** — never swept. Should help the square-wave edges directly.
7. **Band-split feedforward** (`roadLPHz`, crossover ~1-2 Hz) — now on a clean signal.
8. **Auto-detect `cfg.sign` at init.**
9. ~~Decide whether to bake the §5.8 winner into the defaults~~ **DONE (session 6, files only).** Both default-holding places now read `kp45 kd8 ki0 intMax3 ffbCancel1(=menu 100%) forceMax10 slewMax60 posFilterHz20`: the `cfg` block in `autopilot.lua` and the jbeam `variables` rows. `$ap_slew` was added (slider + `TUNE_MAP` row + `"slewMax": "$ap_slew"` mapping) so the ramp no longer reverts on spawn. **Still open: the player's config preset overrides these and must be updated by the player** (set the sliders to the values above and re-save the preset, or delete the preset's `vars` block so the jbeam defaults apply). Also still open: this bake has never been run at speed (§5.3.4), so treat the defaults as a *parking* baseline.

### 5.4 RESOLVED (2026-12-16): the "dead seam" was the FFB gate, not the 200 Hz block

The §5.4 signature — correct `externalForce`, `forceAtDriver` exactly `0.0000`, wheel never moving, with `curForceLimit=10` and `coef=30` healthy — reproduced cleanly in session 3 and is explained by §0.15: `FFBID < 0` (or no seated player) disables **both** the FFB output and the wheel→road passthrough, so both signals freeze at 0. It is `-1` during/after a respawn until the wheel driver re-registers, which is exactly when a scripted run tends to start. A direct console `hydros.setExternalForce()` "working" a moment later just means the gate had re-opened by then.
Mitigation now in the code: `ffbGateReason()` reads `hydros.getFFBID()` + `playerInfo.anyPlayerSeated` and is checked by `actuable()` **and** by the `seq`/`tauStep` open-loop paths, so a run against a closed gate is refused with a reason instead of silently logging zeros. `metrics()` exposes `ffbID` and `seated`. Outcome-based watchdogs are unreliable here — a static equilibrium hold looks identical to a dead seam.

### 5.5 PID test track — menu ON/OFF switch + 0.2 Hz square-wave tracking (2026-12-16)

**Requested behaviour:** a toggle in the tuning menu; when ON, the steering servo tracks a **0.2 Hz square wave between −25% and +25% of steering lock**. **Player-confirmed working from the tuning menu.**

**jbeam** (`vehicles/common/autopilot.jbeam`): 8th variable, the switch — a range pinned to two stops because 0.41 has no boolean type (§0.13):
```json
["$ap_pid", "range", "%", "Autopilot", 0, 0, 100, "PID Test Track", "OFF/ON switch ...", {"minDis":0,"maxDis":100,"stepDis":100}]
```
plus `"autopilot": { ..., "pidTrack": "$ap_pid" }`.

**New cfg keys** (all validated at init): `pidTrack=0` (0/1 flag), `trackHz=0.2`, `trackAmp=0.25` (norm lock units), `trackDur=0` (**0 = run until the switch is OFF**; a positive value bounds the run for scripted measurement). There is **no** speed key — `trackMaxSpeed` was removed, see §0.17.
±0.25 norm = **±63.8° at the game wheel** (`steeringWheelLock=510`, ±1 = ±255°) = **±112.5° at a 900° wheel**, i.e. a 225° G29 sweep every 2.5 s.

**Implementation:** `gen.kind='square'` in `servoStep` — `ref = center ± amp` by `u % period < period/2`, `refRate = 0` on the flats (so `Kd` sees `-wheelRate`, pure damping, and the step edges are carried by `Kp`). `startTrack()` engages on the half-cycle the wheel is already on, so switching ON never commands a full lock-to-lock step from a standstill. `applyTrackToggle()` is called from the 5 Hz slider poll.

**Switch semantics (edge trigger):** rising edge → a run. `trackDur=0` → `dur=nil` → the `if g.dur and u > g.dur` auto-stop branch never fires, so **it runs indefinitely until the switch is flipped OFF** (or `disarm()`). While the switch stays ON the edge is consumed, so a run cannot restart itself; OFF stops a menu run; OFF→ON starts another. At run end (or OFF) the servo returns to passthrough (`armed=false`, `release()`). `init()`/`reset()` leave the edge unarmed, so a switch that is still ON starts a fresh run on a respawned car — that is how a menu drag reaches us (the drag respawns, §0.11).
Note: with no speed gate the sweep continues while the car is moving and the car steers with it. Above the force limit the servo simply loses authority and the wheel goes limp rather than being clamped (§0.17).
**Safety gates:** the normal `actuable()` gates including the FFB-gate check. **No speed gate** (removed 2026-12-16 at the player's request, §0.17) — `disarm()` or flip the switch OFF before driving.
**Console twin:** `autopilotCtl.track(on, amp, hz, dur)` — never writes the menu record. `autopilotCtl.menuSync(false|true)` pauses/resumes the slider poll (the safe way to drive console gain sweeps). `sliders().toggle` and `metrics().tracking/.trackSource/.ffbID/.seated` report state.

**What crashed and the fix.** The run's auto-stop called `writeTrackRecord(0)` — a write to `$ap_pid` **from inside the physics step**. That commits vehicle config, i.e. requests a vehicle respawn from inside `onPhysicsStep`, giving three `onSpawnError` teardowns and then a full crash. All four record-write sites are gone (`writeTrackRecord` deleted; `tune()` mirroring deleted; `disarm()` and `M.track()` no longer write). Menu records are read-only to the controller — this is a HARD RULE in the file header.

**Measured while it worked** (`ref/autopilot_log_square_kp60_2026-12-15.csv`, kp=60 kd=4 fmax=10; **that run predates `headroom = 1.0` — hence the ceiling of 7 — and predates the G29 response curve, so its force columns are superseded**): `ref` toggled ±0.2500 with half-periods of exactly 2.500 s (0.200 Hz), `armed=1` for the whole run, wheel physically swept **−0.485 … +0.423**, `forceCmd` saturated at ±7 (= `cfl 10 × headroom 0.7`). Overshoot ~80% → too hot; see §5.3.4. A zero-torque control run (`forceMax=0`) confirmed the generator with wheel and force pinned at exactly 0.

### 5.6 PHYSICS TAP — direct read of the road term via `hydros.testHook` (2026-12-16) — IMPLEMENTED, VERIFIED LIVE

`roadFF()` could only **estimate** the car's reaction, because the road term of `hydros.lua:213` is unreadable: `wheelDispl` is a local argument of `FFBcalc` (`:211`), `vehicleFFBForceCoef` is a file-local (`:44`), `shDif` exists only at `:461`. But `:464-465` calls an optional public seam immediately before `FFBcalc`:

```lua
runFFBCalc, hydroPos = M.testHook(dtSim, simWheelPos, hydroPos / max(1, FFBhcount))
```

`simWheelPos` is already divided at `:462` and `shDif` is formed at `:461`, so **`arg2 − arg3` is exactly the `wheelDispl` handed to `FFBcalc` at `:470`**. The tap therefore measures `P = coefCurrent · kveh · wheelDispl · kps` at the summing junction — the same domain our own `externalForce` lands in.

**Contract / safety** (it runs inside `hydros.update` at 2 kHz and the game does **not** pcall it — an error here tears the vehicle down like any other uncaught physics-step error):
- **Must return a truthy first value.** A nil/false first return sets `runFFBCalc = false` and **skips `FFBcalc`**, silently killing all FFB and all servo authority.
- **The second return value is provably dead.** `hydroPos` is a per-frame local declared at `:426` and is never read after `:465` (`shDif` was already formed at `:461`; `FFBcalc` does not take it). Verified in source, so handing it back verbatim is a guaranteed no-op. **Do not turn this into a write.**
- Type-guarded, allocation-free, no reachable error path; `tapN` capped at 65536 so an orphaned hook cannot accumulate forever.
- **Refuses to install over a foreign hook** rather than chaining silently (a foreign hook may legitimately return false or rewrite `hydroPos`). Self-heals after respawn (a vehicle swap re-requires `hydros`, giving a fresh module table with `testHook = nil`); gives up after 3 steals instead of fighting over the seam.

**Surface:** `cfg.physicsTap = 1` (install at load; 0 = never touch `hydros`), `autopilotCtl.tap(false|true)` (also clears the give-up latch), CSV `displ,physF,tapN`, and `metrics().tapInstalled / tapCalls / tapDispl / tapTerm / tapCoef / tapKveh / tapKps / tapBlocked / tapDetach / tapGiveUp / roadFminusTap`.

**Verified live 2026-12-16:** `tapInstalled = true`, `tapBlocked = nil`, `tapCalls` grew at **1999.7 /s** (= the 2 kHz physics rate, so the seam is live), `tapN = 20` on every CSV row (2000 Hz ÷ `servoHz` 100), `tapCoef` matched `coefCurrent` exactly, `tapKveh = 12` (confirms §0.19), `displ` ±0.0045 hydro units, `physF` −1.58 … +1.72 game force units at parking. FFB and self-centring unaffected by installing the hook.

**Caveats:** `displ`/`physF` are **servo-period means** (folded in `tapFold`, called just before `servoStep`) while neighbouring CSV columns are instantaneous. `tapN` is the count in the *in-progress* window (0–20), not a constant — use `tapCalls` for liveness. `physF = 0` means "centred **or** gated" — always cross-check `metrics().seated` / `ffbID` (§0.15).

### 5.7 "Road Feel Cancel does nothing" — DIAGNOSED and FIXED (2026-12-16, live data)

Report: toggling **Road Feel Cancel** in the tuning menu felt identical, road as normal. It is **not** a plumbing failure and it is **not** inert — the number being cancelled was estimated too badly to cancel anything.

Plumbing check (armed, square wave from the menu, parking, `kp=30 kd=10 ki=15 fmax=10 ffb=100%`): `sliders().present['$ap_ffb'].menu = 100` → `cfg.ffbCancel = 1.0`. Fine (§0.21).

793-row recording, one full 5 s square cycle (`ref/autopilot_log.csv`, the pre-`roadFSrc` build):

| quantity | value |
|---|---|
| `physF` — tap, the **real** disturbance | RMS **1.334**, range −1.58 … +1.72 |
| `roadF` — old reconstruction, **what was actually cancelled** | RMS **1.145** → only **86%** of the disturbance |
| reconstruction error `roadF − physF` | mean **−0.000** (unbiased), **p90 1.081**, max **1.273** |
| `forceCmd` | peak **±5.18**, **0/793** rows at the ceiling of 10 — `slewMax = 12/s` was binding, not authority |
| tracking `\|err\|` | mean 0.162, p90 0.49, max 0.53 against a ±0.25 reference — sluggish |

**Why it feels like nothing.** The torque at the driver's hands is `forceAtDriver ≈ physF − forceCmd`. With `ffbCancel = 1` that becomes `(physF − roadF) − PID`: the road term is **replaced by the estimation error**, whose p90 (1.08) is nearly as large as the disturbance it removed (1.33 RMS). Cancelling a 1.3-unit disturbance with a 1.1-unit-error estimate leaves the hands feeling a similar magnitude of unpredictable torque. Compounding it: at parking speed the disturbance is only ~1.3 of 10 full-scale units (~0.26 Nm at the G29), while the game's **damping** term and the wheel hardware's own friction are not in the cancelled term at all — so most of what reads as "road feel" was never a candidate for cancellation.

**Fix applied:** `roadFF()` now uses the tap value (`cfg.roadFSrc = 1`) — the disturbance measured in the same domain our `externalForce` lands in, so cancellation is exact there and immune to smoothing / damping / softlock / compression / response-correction. `roadFSrc = 0` restores the old path for A/B; both are always computed and logged (`roadF` = used, `estF` = reconstruction, `physF` = tap).

**Bonus correction to old §4.2:** the claim that full cancellation "removes from the driver's hands … FFB damping and softlock" is **wrong for a summing-junction feedforward** — damping (`:257`) and softlock (`:269`) are added **after** the sum, from wheel motion, so they survive cancellation. What is lost is only the spring / scrub / G-force content of the term being cancelled. This strengthens the case for `ffbCancel` and for the §5.3.5 band-split.

**Test to run (console, no respawn):** `menuSync(false)` → same `tune()` gains both times → record 2 cycles at `ffbCancel = 0`, then 2 at `ffbCancel = 1` → expect `roadF == physF` (now the same signal), and check the hand-feel residual `forceAtDriver − (physF − forceCmd)`; at speed the wheel should go clearly lighter with 1.

### 5.9 Idle road-feel cancellation / power steering (session 6, 2026-12-16) — IMPLEMENTED (files only, not yet run live)

**Motivation.** `ffbCancel` (§5.7) only acts while the servo is running, so a disarmed car always gave full road feel. The player wants to (a) keep the autopilot's tuned cancellation and (b) independently choose how much road feel to keep when driving by hand — and to use the mechanism as **power steering** on cars that have none.

**Mechanism.** `roadFF(ffb)` now takes the cancel fraction as a parameter (default `cfg.ffbCancel`). The disarmed fall-through in `servoStep` (previously `release()` → zero torque) instead applies `applyTau(roadFF(cfg.ffbCancelIdle), dt)` when `cfg.ffbCancelIdle > 0`, gated by `actuable()` exactly like the armed path. It is **pure feedforward from the measured tap term** — no PID, no integral, no position hold — so it never fights the driver and cannot wind up; it only ever ADDs `-fraction*roadF/sign`. `S.cancelNow` records the fraction actually in effect (0 / `ffbCancel` / `ffbCancelIdle`) and is logged as CSV column 22.

**Two independent knobs.** `ffbCancel` (`$ap_ffb`, default 100 %) = autopilot-on cancellation. `ffbCancelIdle` (`$ap_ffbi`, default 0 %) = servo-off manual road-feel scale. Default 0 preserves the historical disarmed behaviour until the player asks.

**Honest caveats (state these to the player):**
- Cancelling the road reaction also removes **caster self-centring and on-centre feel** — at `ffbCancelIdle=100 %` the wheel will not return to centre on its own. Mid values are the power-steering compromise.
- The game's **always-on FFB damper** (`hydros.lua:237-257`, gotcha §0.25) is NOT cancelled and is still felt even at 100 % — confirmed by the jacked-wheel test. So this is *partial* power steering: it removes caster/scrub/column friction, not the virtual damper.
- Bonus: with `ffbCancelIdle>0`, `roadFF()` now runs while disarmed, so `metrics().roadF` / the CSV `roadF` column are **live when disarmed** — this supersedes gotcha §0.4 for that case.
- Not yet verified live (needs the §3 re-index + part re-apply). Suggested first test: `menuSync(false)`, `tune(...,ffbCancelIdle=1)` or set the slider, drive at a few speeds, and confirm the wheel goes lighter and `cancelNow=1.00` in the CSV while `armed=0`.

### 5.8 Closed-loop tuning sweep (2026-12-16 session 5, `smallgrid`, parked) — DONE

**Method.** Every gain change via `menuSync(false)` + `tune()` — never the menu (§0.11, §0.20). Console sweep `track(true, 0.25, 0.2, dur)`. One continuous recording per round with the gains switched mid-run, so segment boundaries are exact and the wheel never re-homes between sets. Metrics per square edge: overshoot past target / step size, settle to within 0.02 norm (2% of lock), steady-state error over the final 0.6-0.8 s, IAE per half-period, sign-crossing count (ringing).

**Round 1 — coarse, 7 segments, 4-9 edges each** (`outputs/tune_sweep_smallgrid.csv`, 6564 rows). Common: `ffbCancel=1`, `forceMax=10`, `slewMax=60`, `ki=0` unless noted.

| gains | settle (2%) | ssErr (norm) | IAE/half |
|---|---|---|---|
| kp30 kd5 | 0.70 | 0.0126 | 0.198 |
| kp30 kd10 | 1.44 | 0.0164 | 0.238 |
| kp30 kd20 | 2.48 | 0.0292 | 0.370 |
| kp15 kd5 | 2.48 | 0.0241 | 0.320 |
| kp60 kd20 | 1.19 | 0.0049 | 0.225 |
| kp60 kd35 | 2.30 | 0.0153 | 0.292 |
| kp30 kd10 ki3 | 1.73 | 0.0132 | 0.257 |

**`kd` is the dominant lever and more damping is worse**: at kp30, kd5 -> 0.70 s, kd10 -> 1.44 s, kd20 -> 2.48 s. The plant is heavily friction/road-load dominated (§4.1), so extra D mostly fights itself.

**Round 2 — refinement, 5 segments** (`outputs/tune_sweep_round2.csv`, 3301 rows), including the `ffbCancel` A/B:

| segment | overshoot | settle | ssErr | IAE |
|---|---|---|---|---|
| kp45 kd5 ffb1 | 4.3% | 0.62 | 0.0015 | 0.179 |
| kp30 kd2.5 ffb1 | 5.0% | 0.66 | 0.0057 | 0.189 |
| kp45 kd8 ffb1 | 1.2% | 0.63 | 0.0045 | 0.186 |
| **kp30 kd5 ffb0** | 0.0% | **2.48** | **0.0517** | 0.262 |
| kp30 kd5 ki1.5 ffb1 | 0.0% | 0.54 | 0.0071 | 0.190 |

**`ffbCancel` A/B at identical gains (kp30 kd5): settle 0.54 s vs 2.48 s, ssErr 0.0071 vs 0.0517.** That is 4.6x faster settling and 7x smaller steady-state error — **the §5.7 fix is validated; Road Feel Cancel now demonstrably works** (it did nothing before, because the feedforward was cancelling a badly-estimated number).

**Final A/B/C — 16-18 edges each, 42-48 s per set** (`outputs/tune_final_ABC.csv`, 7251 rows). This is the reliable comparison (§0.24); the earlier short segments disagreed.

| segment | overshoot med [max] | settle med [max] | ssErr | IAE | in-tol % | sat % |
|---|---|---|---|---|---|---|
| C1 kp30 kd5 ki1.5 intMax3 | 0.0 [2.4] | 0.54 [**2.12**] | 0.0068 (1.7 deg) | 0.189 | 71.6 | 0.1 |
| **C2 kp45 kd8 ki0 intMax3** | 1.1 [4.3] | **0.52 [0.80]** | **0.0048 (1.2 deg)** | **0.181** | **77.5** | 1.6 |
| C3 kp30 kd10 ki1.5 | 0.0 [0.0] | 1.65 [2.30] | 0.0162 (4.1 deg) | 0.260 | 31.5 | 0.0 |

**Winner: C2 — `kp=45 kd=8 kff=0 ki=0 intMax=3 ffbCancel=1 forceMax=10 slewMax=60 posFilterHz=20 roadFSrc=1 physicsTap=1`.**
- Median settle ties C1, but the **tail** is far better: max settle 0.80 s vs C1's 2.12 s. Best ssErr, best IAE, best in-tolerance fraction.
- **The integral buys nothing parked and adds tail risk.** At parking there is no trim bias to remove; `ki` should only be needed once driving (§4.2 / §5.3.3). If a small `ki` is wanted later, `ki=1.5 intMax=3` was the best integral setting tried.
- **`slewMax` 12 -> 60 was a large win** and confirms the previous session's suspicion: at `slewMax = 12` the sweep was **slew-limited, not authority-limited** (`forceCmd` peaked +-5.2 against a ceiling of 10, 0/793 rows saturated, and ramping full force alone cost ~0.42 s).
- **Saturation is essentially absent at the winner** (1.6% of samples), so at parking speed force authority is not the binding constraint — the disturbance is only ~1.4 of 10 units (§4.2).
- `posFilterHz = 20` was inherited from the preset and never swept; it sets the noise floor on the D term, so it interacts with `kd`.

~~**The tuned set is NOT persistent — re-apply it after any respawn.**~~ **RESOLVED in session 6 (§5.3.9): the winner is now the file + jbeam default, and `slewMax` has its own slider.** The trap as it stood in session 5, kept for context: `slewMax` had no slider at all, so it reverted to the file default **12** on every spawn; and while `menuSyncPaused = true` the sliders are ignored, but the moment it is resumed (or the car respawns) the preset values `kp=30 kd=10 ki=15 intMax=10` are re-pulled and overwrite the tuned gains. Re-apply with:
```lua
autopilotCtl.menuSync(false)
autopilotCtl.tune(45, 8, 0, 10, 60, 0, 3, 1)   -- kp,kd,kff,forceMax,slewMax,ki,intMax,ffbCancel
```
Baking it into the jbeam defaults + the preset (§5.3.9) is the permanent fix — **the jbeam/Lua half of that is DONE (session 6); the preset half is the player's.**

**Not yet tested:** the winner at speed (§5.3.4), `kff` (§5.3.6), `posFilterHz`, and anything above ~4 norm/s wheel rate.

**Safety during sweeps:** `errors = 0`, `dead = false` across all 3 rounds (~15 000 servo steps, ~1.3 M tap calls); `realdt` stayed 0.0166-0.0168 so FFB authority never dropped; no `onSpawnError`.

### 5.10 At-speed closed-loop sweep (session 6, 2026-12-16) — DONE, live

**Setup.** ETK 844 id 57536, `smallgrid` empty plane, **cruise control 60 km/h** (airspeed held 16.7-16.9 m/s throughout), `ffbCancel=1`, `forceMax=10`, `slewMax=60`, `posFilterHz=20`, `roadFSrc=1`, tap live. Excitation = the PID test track at **amp 0.08 norm** (NOT 0.25 — a ±25% square wave at 60 km/h is a ~15 m/s² tire-saturating swerve; the player had it running and I stopped it first). `trackHz=0.2`, one continuous 50 Hz recording, gains switched mid-run via `tune()` with `menuSync(false)` (no record writes). 23-26 edges per set (well over the §0.24 bar), ranked on **max settle**. Settle tol 0.0064 norm (8% of step, matching §5.8's 0.02/0.25).

| set | gains | edges | overshoot med[max] | settle med[max] | ssErr | IAE | sat% |
|---|---|---|---|---|---|---|---|
| A | kp45 kd8 ki0 (baked parked winner) | 26 | 0.0[0.0] | 1.19[1.58] | 0.0043 | 0.0624 | 0 |
| B | kp30 kd4 ki10 (player preset) | 25 | 0.0[1.5] | 1.39[2.08] | 0.0029 | 0.0634 | 0 |
| C | kp60 kd8 ki0 | 24 | 0.0[0.0] | **0.58[0.78]** | 0.0063 | 0.0536 | 0 |
| D | kp60 kd8 ki1.5 intMax3 | 23 | 0.0[0.0] | 0.80[1.18] | **0.0040** | **0.0482** | 0 |

**Findings.**
- **Higher P wins at speed.** kp60 halves the settle vs the parked winner (0.58-0.80 s vs 1.19 s) with zero overshoot and **zero saturation** (sat 0% everywhere — at 60 km/h the ±0.08 excursion needs only a few of the 10 force units, so authority is not the limit; the limit is the wheel plant + the stale-`P` residual `dP`).
- **The parked winner (kp45) is sluggish at speed** — settle 1.19[1.58] vs kp60's 0.58[0.78]. §5.8's "more damping is worse" still holds (kd8 kept); the change is P, not D.
- **A small integral trims the offset without the slow tail.** C (ki0) has the fastest settle but the largest ssErr (0.0063 ≈ 1.6° wheel); D (ki1.5) cuts ssErr to 0.0040 and gives the best IAE (0.0482) at a modest settle cost. Contrast B (ki10): its integral is too strong and low kp makes it the slowest (max settle 2.08). So at speed, `ki≈1.5 intMax3` is the right trim, `ki=10` is too much.
- **Recommendation:** at-speed set **`kp60 kd8 ki1.5 intMax3`** (D) as the balanced default; `kp60 kd8 ki0` (C) if fastest transient is wanted and a ~1.6° wheel offset is acceptable. NOTE `kp60` is the `$ap_kp` slider ceiling — if a future sweep wants to push P further, raise the slider max (engineering clamp in `TUNE_MAP` is also 60).
- **Caveat:** this is one speed (60 km/h) and one amplitude (0.08). The optimum P may keep rising with speed until it hits the slider ceiling or excites wheel shake; not yet swept. `kff` is inert for the square-wave track (`refRate=0`), so it was correctly excluded.
- **Live state after the sweep:** menu control restored (`menuSync(true)`), menu re-pulled the preset gains, no run restarted, `errors=0 dead=false`. The at-speed set is NOT baked into defaults yet (the parked winner remains the shipped default) — re-bake is a pending player decision.

### 5.10b At-speed force-ringing sub-sweep (session 6, ±0.20 norm, 60 km/h) — DONE, live

**Why.** The player observed underdamped oscillations that the **steering-angle** trace hides: `input.state.steering.val` is low-pass filtered by the game, and the mod adds `posFilterHz=20` on top, so the logged `wheel` column (the filtered position the servo sees) looks smooth even when the **force** is ringing. The unfiltered force signals (`forceAtDriver`, `physF`) expose it. Metric requested: **zero-crossings per reference cycle of the force**.

**Setup:** same as §5.10 but **amp 0.20** (player: ±25% sway is fine on this car; used 0.20 as requested), 21-24 cycles/set, `ffbCancel=1 forceMax=10 slewMax=60 posFilterHz=20`. Probed **kd** directly (the underdamping hypothesis). CSV `ref/autopilot_log.csv`; plot `outputs/force_ringing_atspeed.png`.

| set | gains | force Z-crossings/cycle (de-meaned) | hold force RMS (after 1.2 s) | angle settle med[max] | force sat% |
|---|---|---|---|---|---|
| P1 | kp60 **kd4** | **69.4** (~7 Hz chatter) | 0.52 | 0.68[**2.14**] | 0.2 |
| P2 | kp60 **kd8** | **12.4** (best) | 0.42 | **0.66[0.68]** | 0 |
| P3 | kp60 **kd15** | 19.6 | 0.22 | 0.90[1.04] | 0 |
| P4 | kp45 kd8 | 16.6 | 0.27 | 0.74[0.88] | 0 |

**Findings.**
- **The angle trace lies; the force trace does not.** In all four sets the filtered `wheel` is smooth, but `forceAtDriver` reveals the dynamics. `kd4` shows a **persistent ~7 Hz force chatter** through the whole hold (broadband, near Nyquist in FFT — a limit-cycle, not a clean 2nd-order mode) and its angle max-settle blows out to 2.14 s. This is exactly the oscillation the player felt.
- **kd8 is the damping sweet spot at speed too** — fewest force crossings (12/cycle), cleanest flat force hold, tightest angle settle (max 0.68 s). Confirms §5.8's "kd8 right, more D is worse" at 60 km/h, now proven on the force signal.
- **kd15 is worse, not better:** the extra D amplifies the (filtered) wheel-rate noise into visible low-frequency force ringing after each edge (see plot P3) and slows angle settle. So the earlier "less D is better" is NOT "as little D as possible" — kd4 is far worse than kd8. There is a genuine optimum near kd8.
- **Recommendation unchanged and strengthened:** at-speed core = **kp60 kd8** (ki1.5 optional trim from §5.10). Do NOT lower kd below ~8 at speed (chatter); do not raise it past ~10-12 (noise-driven ringing).
- **Caveat:** ringing is broadband (FFT peak near Nyquist at 50 Hz recording), so the zero-crossing count is the robust metric, not a single resonant frequency. A finer recorder rate (`rateHz`) would resolve the chatter frequency; not needed for the tuning call.

### 5.10c At-speed ±0.20 integral sweep (session 6b, 2026-12-16) — DONE, live

**Why.** The player observed large asymmetric steady-state offsets at ±0.20 norm (wheel reaching ~21% one direction, ~18% the other) with the preset `kp30 kd4 ki10`. Diagnosis: at ±0.20/60 km/h the road force `physF` is ±5.4 game force units — more than half the `forceMax=10` ceiling. With `kp=30`, the P term at a step edge is only 12, so on the "hard" side `raw = 12 + 5.4 = 17.4` saturates (integral frozen by anti-windup) while on the "easy" side `raw = 12 − 5.4 = 6.6` does not (integral accumulates). This **asymmetric anti-windup** biases the integral directionally.

**Setup.** ETK 844 id 57536, `smallgrid`, cruise 60 km/h (airspeed 16.4–17.1 m/s), `ffbCancel=1`, `forceMax=10`, `slewMax=60`, `posFilterHz=20`, `roadFSrc=1`, tap live. Excitation = PID test track at **amp 0.20 norm** (±51° game wheel), `trackHz=0.2`, one continuous 50 Hz recording, gains switched mid-run via `tune()` with `menuSync(false)`. 24–34 edges per set, ranked on max settle. Settle tol 0.0064 norm (3.2% of step).

| set | gains | edges | ssErr+ | ssErr− | ssErr_avg | asym | settle med[max] | IAE | sat% |
|---|---|---|---|---|---|---|---|---|---|
| A | kp45 kd8 ki0 | 34 | +0.0156 | −0.0063 | 0.0110 | +0.009 | 2.41[2.48] | 0.355 | 6.4 |
| B | kp45 kd8 ki5 intMax5 | 27 | +0.0061 | −0.0035 | 0.0048 | +0.003 | 1.64[2.48] | 0.339 | 4.6 |
| C | kp45 kd8 ki10 intMax8 | 24 | +0.0008 | +0.0025 | 0.0017 | −0.002 | 1.15[1.32] | 0.336 | 4.8 |
| D | kp45 kd8 ki15 intMax10 | 30 | −0.0022 | +0.0065 | 0.0043 | −0.004 | 1.01[2.48] | 0.332 | 6.0 |
| E | kp30 kd8 ki10 intMax10 | 28 | −0.0044 | +0.0085 | 0.0064 | −0.004 | 1.44[2.48] | 0.413 | 0.9 |
| **F** | **kp50 kd8 ki10 intMax8** | **33** | **+0.0022** | **+0.0015** | **0.0019** | **+0.001** | **1.10[1.24]** | **0.317** | **7.7** |

**Findings.**
- **ki=10 intMax=8 is the sweet spot.** ki=0 leaves 0.011 error (5.5% of step); ki=5 half-corrects; ki=10 fully compensates; ki=15 overshoots (reverse asymmetry, settle tail to 2.48s).
- **Higher kp reduces saturation asymmetry.** kp50: 7.7% sat (both sides saturate equally → symmetric anti-windup → no bias). kp30: 0.9% sat (only one side saturates → asymmetric bias).
- **Asymmetry eliminated:** kp50 ki10 gives asym = 0.0008 norm (0.4% of step) vs 0.009 with ki=0.
- **kd=8 mandatory** (§5.10b proved kd=4 produces ~7 Hz force chatter at speed).
- **Recommendation: `kp50 kd8 ki10 intMax8`** — baked as the new default.

### 5.10d Sine tracking validation (session 6b, 2026-12-16) — DONE, live

**Why.** Validate the closed-loop frequency response of the baked defaults (`kp50 kd8 ki10 intMax8`) to characterize bandwidth, resonance, and the force-ceiling limit.

**Setup.** Same car/speed/gates. Excitation = `wiggle(0.20, f, 75)` at f = 0.2, 0.5, 1.0, 2.0 Hz (sine centered on the wheel position at start, −0.24 norm; the DC offset does not affect the transfer function). 75s per frequency, 50 Hz recording. FFT-based fundamental amplitude and phase (Hann window, bin at signal frequency). THD = harmonic power / fundamental power (2nd–5th).

| Freq | cycles | |H| (fund) | phase lag | THD% | sat% | peak force | RMS err | peak err |
|---|---|---|---|---|---|---|---|---|
| 0.2 Hz | 12.5 | **1.001** | +8.5° | 4.6 | 0.0 | 8.45 | 0.021 | 0.042 |
| 0.5 Hz | 35.5 | **1.104** | +14.8° | 10.0 | 7.2 | 10.00 | 0.045 | 0.094 |
| 1.0 Hz | 73.0 | **0.842** | +66.3° | 19.0 | 31.8 | 10.00 | 0.166 | 0.284 |
| 2.0 Hz | 148.0 | **0.189** | +117.5° | 12.9 | 21.8 | 10.00 | 0.178 | 0.370 |

**Findings.**
- **Excellent tracking at 0.2 Hz** (the autopilot's nominal operating range): unity gain, 8.5° phase lag, 4.6% THD, zero saturation.
- **Mild resonance peak at 0.5 Hz** (|H| = 1.10, +0.85 dB): the integral (ki=10) interacting with the compliant plant creates a Q ≈ 1.1 peak. Not a practical concern.
- **Bandwidth ≈ 1.5 Hz** (phase crosses 90° between 1.0 and 2.0 Hz).
- **Force saturation is the limiter above 1.0 Hz** (32% of samples at the ±10 ceiling at 1.0 Hz). The servo needs more force for the higher acceleration but `forceMax=10` is the game's hard FFB ceiling.
- **2.0 Hz is untrackable** (|H| = 0.19): the wheel barely follows. Phase > 117° means the servo fights the reference half the time.
- **Practical implication:** real driving (lane changes, gentle curves) is 0.1–0.3 Hz — tracked perfectly. Highway corrections reach 0.5–1.0 Hz — trackable but with increasing lag and the force ceiling becoming the bottleneck.

## 6. Controller: API, config, implementation notes

`lua/vehicle/controller/autopilot/autopilot.lua` (**1293 ln**). Console API (vehicle VM, `_G.autopilotCtl`):
`wiggle(a,f,dur)`, `step(v,dur)`, `hold(v)`, `tauStep(v,dur)`, `seq({v...},hold,gap)`, `track(on,amp,hz,dur)` (§5.5), `disarm()`, `tune(kp,kd,kff,forceMax,slewMax,ki,intMax,ffbCancel,ffbCancelIdle)` (live `cfg` only — does **not** write menu records, §5.5), `menuSync(on)` (pause/resume the slider poll), `tap(on)` (§5.6), `sliders()`, `metrics()`, `resetMetrics()`, `record(true|false)`.

Servo law (on a `servoHz` sub-step):

```
e      = ref - thetaW                     [normalized lock units, ±1 = ±lock/2 deg]
edot   = refRate - thetaW_dot
roadF  = clamp( (roadFSrc==1 ? tapTerm : forceAtDriver - sign*force), ±roadFMax )  -- the car's reaction
cmd    = sat( kp*e + kd*edot + kff*refRate + integ + ffbCancel*(-roadF/sign), forceMax )
integ += ki*e*dt   (frozen while cmd saturates, clamped to ±intMax, cleared in release())
```

`roadFF()` is shared by the closed-loop, `seq` and `tauStep` paths, so an open-loop staircase can be run with the car's reaction nulled. `roadFSrc` selects the source; both are always computed so the A/B diagnostic survives either setting (§5.6 / §5.7).

**Current tuning parameters.** Two sets matter:

| knob | **§5.10c winner (F)** | **file `cfg` default (baked s6b)** | **jbeam default (baked s6b)** | player's preset (NOT updated) | menu slider | menu range |
|---|---|---|---|---|---|---|
| `kp` | **50** | **50** | **50** | 30 | `$ap_kp` | 0-60 |
| `kd` | **8** | **8** | **8** | 4 | `$ap_kd` | 0-10 |
| `ki` | **10** | **10** | **10** | 10 | `$ap_ki` | 0-20 |
| `intMax` | **8** | **8** | **8** | 10 | `$ap_imax` | 0-10 |
| `ffbCancel` | **1.0** (menu 100 %) | **1.0** | **100 %** | 1.0 (100 %) | `$ap_ffb` | 0-100 % |
| `ffbCancelIdle` | 0.0 | **0.0** | **0 %** | — | `$ap_ffbi` | 0-100 % |
| `forceMax` | **10** | **10** | **10** | 10 | `$ap_fmax` | 0-10 |
| `posFilterHz` | **20** | **20** | **20** | 20 | `$ap_filt` | 1-30 Hz |
| `slewMax` | **60** | **60** | **60** | — (no preset entry) | `$ap_slew` | 1-150 |
| `pidTrack` | 0 = OFF | 0 | 0 | 0 | `$ap_pid` | 0/100, two stops |

File-only now: `roadFSrc = 1`, `physicsTap = 1` (`slewMax` moved into the slider set in session 6). **Precedence, top wins: config-preset `vars` > jbeam `variables` default > `cfg` literal in the Lua.** So on the test car the preset still wins and the baked defaults will NOT be visible until the preset is updated or its `vars` entries removed. The live column is what the running game held at the end of session 5 — the C3 set, **not** the winner, and it is still pre-bake.

File-only (no slider): `kff=0 deadband=0.0015 rateHz=50 physicsTap=1 roadFSrc=1 roadFMax=6 headroom=1.0 tuneSyncHz=5 servoHz=100 rateLimit=12 dtMin=1e-4 dtMax=5e-2 realdtMax=0.09 cflMin=0.5 sign=-1 trackHz=0.2 trackAmp=0.25 trackDur=0`. **28 keys** are validated at init (`tauMax` is a dead legacy alias nothing reads); `actuable()` refuses to arm while any is invalid. `deadband`, `rateLimit`, `headroom`, `physicsTap`, `roadFSrc`, `kff` and the track parameters are file/console-only (`slewMax` left this list in session 6 — it has `$ap_slew` now). **`slewMax` is 60 in the file AND behind the new `$ap_slew` slider** (session 6) — the §5.8 revert-to-12 trap is closed. (`trackAmp` 0.25 norm = **±63.75° at the game wheel**, confirmed live via `sliders().toggle.ampDegGame`.)

CSV columns (22): `t,ref,wheel,wheelRate,err,cmdRaw,forceCmd,forceExt,forceAtDriver,curForceLimit,coefCurrent,airspeed,armed,roadF,estF,integ,realdt,blocked,displ,physF,tapN,cancelNow`. `roadF` = the value the feedforward **used**; `estF` = the `forceAtDriver` reconstruction; `physF`/`displ` = the tap's servo-period **means**; `tapN` = samples in the in-progress window (§5.6); `cancelNow` = the ffbCancel fraction actually applied this step (0 / `ffbCancel` / `ffbCancelIdle`, §5.9).

**Game state at the end of session 6b (2026-12-16):** BeamNG **running and MCP-connected**, map **`smallgrid`**, ETK 844 id 57536, part installed, `ready=true dead=false errors=0 cfgProblems={}`, controller **disarmed**, `ffbID=0`, `curForceLimit=10`, `coefCurrent=300` (at speed). **`menuSyncPaused = false`** (menu control restored). Live gains = baked defaults (`kp=50 kd=8 ki=10 intMax=8 ffbCancel=1 forceMax=10 slewMax=60`). Menu switch `$ap_pid` reads ON (100) — the player left it on; it will start a square-wave run on the next respawn. `ref/autopilot_log.csv` holds the sine tracking run. Console log shows only other mods' missing-texture and duplicate-part-name errors, unrelated to this mod.

**Crash note:** BeamNG crashed once this session, but only **after** the wheel had already dropped off the input-device layer (§0.22). The mod was not implicated: `errors = 0` and `dead = false` throughout, and the servo was disarmed at the time.

**Static verification of the final files:** `autopilot.lua` parses as valid Lua (`luaparser`, 1216 lines); recorder format arity re-checked after the CSV change — **a 21st argument had been added without a 21st format specifier, and Lua silently drops extra `string.format` args, so `tapN` would have vanished; caught and fixed**; block balance 0; no unintended global writes; no declaration-before-use violations; zero record-write sites. `autopilot.jbeam` unchanged this session (8 variables + the `pidTrack` mapping).

## 7. Safety rules — three vehicle teardowns and one game crash; do not repeat

**An uncaught Lua error inside a controller's `update()` propagates through `controller.update()` into `onPhysicsStep()` and BeamNG tears the whole vehicle down** (`E onSpawnError: Error 0 spawning vehicle "etk800"`). Symptoms: "error loading vehicle", dead inputs, no FFB torque. **Ctrl+R and `reset_vehicle` do NOT clear it — only `load_level` does.**

Both teardowns came from a nil config field reaching arithmetic at 2 kHz. The file now defends: `guarded()` pcall wrapper on `update`/`reset`/`settingsChanged` (first error → log once, `S.dead = true`, disarm, release torque, never retry); `cfgProblems()` validates every key at init; `metrics()`/`tune()` return **copies** (a console test once corrupted the live `cfg` — never mutate live tables); `finite()` NaN/inf guards; position pre-filter with the rate derived from the filtered signal; torque bounded **before** the slew limiter. Verified: a forced error produced exactly **1** log line and the vehicle survived.

Before **any** torque test, check all three:

1. window focused — `realdt < 0.09`;
2. `curForceLimit` near 10;
3. self-test — `tauStep(1.0, 0.4)` and confirm `hydros.forceAtDriver` actually responds.

A dead seam and an immovable plant look identical in a log. Keep the window focused for the whole test (chatting / tool calls unfocus it and silently remove authority). Warn the user before any test that moves the wheel.

Other rules:
- **NEVER write `v.data.variables[...].val` from the vehicle VM, and above all never from inside `update()`/`servoStep`.** It commits vehicle config, which respawns the vehicle; requesting that from inside `onPhysicsStep` produced `onSpawnError` ×3 and then a **full game crash** (2026-12-16, §0.11 / §5.5). Menu records are read-only to the controller; use `M.menuSync(false)` + `tune()` for console gain sweeps.
- Never call `loadControllerExternal`/`unloadControllerExternal` on a live vehicle once the part owns the lifecycle — that created orphaned instances.
- If `forceAtDriver` freezes to 15 digits, the vehicle's **physics step is disabled** — recover with the VLUA global `updateCorePhysicsStepEnabled()` (`vehicle_main.lua:61`).
- If `onSpawnError` appears: `load_level`, do not attempt Ctrl+R.

## 8. Files

Mod root: `C:\Users\davor\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\autopilot_probe\`

| path | role |
|---|---|
| `mod.json` | "Autopilot (dev)" v0.3 (bumped from 0.2 when the tuned defaults were baked in, session 6) |
| `vehicles/common/autopilot.jbeam` | **the part.** Must stay under a preloaded dir (`vehicles/common/`). Carries the `variables` (9 sliders + the test-track switch + `autopilot` gain mapping) sections (§5.2); **defaults re-baked to the §5.8 winner, `$ap_slew` and `$ap_ffbi` added in session 6 — needs the §3 re-index + part re-apply before the new sliders exist in a running game** |
| `vehicles/autopilot.jbeam` | `{}` placeholder (top-level `/vehicles/` is never scanned) |
| `lua/vehicle/controller/autopilot/autopilot.lua` | the actuator/servo + physics tap (§6) |
| `scripts/autopilot_probe/modScript.lua` | thin GE side: `autopilotProbe.ve(chunk)`, `.metrics()`, `.metricsCb()`; sets `_G.autopilotVeReport` |
| `ref/hydros.lua`, `input.lua`, `electrics.lua`, `vehicle_main.lua`, `controller.lua` | cached stock sources; the line refs used throughout this doc |
| `ref/autopilot_log_staircase_2026-12-15.csv` | **SUPERSEDED** open-loop staircase — pre-response-curve, do not fit (§4) |
| `ref/autopilot_log_square_kp60_2026-12-15.csv` | square-wave run at kp=60 (§5.5) — feature works, ~80% overshoot; force columns pre-response-curve |
| `ref/autopilot_log_speedsweep_2026-12-15.csv` | **SUPERSEDED** road-force-vs-speed sweep — pre-response-curve, do not fit (§4) |
| `ref/autopilot_log_runA_ffbCancel0.csv` | the DEAD run (§5.4) |
| `ref/autopilot_log.csv` | live recorder target (overwritten by `record(true)`); now 21 columns incl. `estF,displ,physF,tapN` |
| `outputs/plant_staircase_smallgrid.csv` (Strata workspace) | **current** open-loop staircase, tap-based (§4.1) |
| `outputs/tune_sweep_smallgrid.csv` (Strata workspace) | tuning round 1, 7 segments (§5.8) |
| `outputs/tune_sweep_round2.csv` (Strata workspace) | tuning round 2 + `ffbCancel` A/B (§5.8) |
| `outputs/tune_final_ABC.csv` (Strata workspace) | **the reliable 16-18-edge comparison** — the winner (§5.8) |
| `outputs/roadF_vs_speed_sweep.png` (Strata workspace) | **SUPERSEDED** plot of the deleted §4.2 fit |
| `beamng-autopilot-mod-plan.md`, `m0-inspection-kit.md` | plan + M0 kit (plan has an M0 addendum) |
| `lua/vehicle/extensions/autopilot_probe.lua` | **dead** — never auto-loaded (vehicle Lua auto-loads `…/extensions/auto/`). Delete when convenient |
| `ref/probe_dir_test` | dead write-test artifact — delete when convenient |

## 9. Roadmap

| # | Deliverable | Status |
|---|---|---|
| **M0** | Instrumentation / ground truth (read hydros, dump steering path, confirm torque injection) | **DONE** (sessions 1–2) |
| **M1** | Mod skeleton + part visible in parts menu + controller lifecycle | **DONE** (session 2, §3) |
| **M2** | Torque-only steering (wiggle the wheel, FFB reproduces it on hardware) | **DONE** (sessions 2–3, §5.5) |
| **M3** | Telemetry + plant identification (CSV recorder, staircase plant ID, closed-loop sweeps, Bode/phase validation, chosen Kp/Kd with ≥45° phase margin) | **DONE** (sessions 4–6b, §4/§5.6–§5.10d) |
| **M4** | Speed control (throttle/brake via electrics or powertrain input path) + gear handling | **NEXT** |
| **M5** | Route following with the wheel-angle loop closed (Pure Pursuit / Stanley) | — |
| **M6** | Destination picking + routing on the AI nav graph, route preview drawn in-world | — |
| **M7** | Safety & arbitration: driver override, e-stop, collision abort, graceful disengage | — |
| **M8** | Polish: CEF UI, per-vehicle presets, save/load, mod packaging | — |

**Remaining from M3 (not blocking M4):** disturbance-vs-speed curve with the tap (§5.3.3), friction split (5), band-split FF (7), sign auto-detect (8), `kff` sweep (§5.3.6), speed-vs-gains curve.

