# BeamNG Autopilot — Control Laws & Algorithms

Reference for the steering autopilot in `autopilot_probe`. This file documents the
**mathematics and algorithms** (servo + navigation + route bake). For gotchas, current
status, and next steps see `HANDOVER.md`.

---

## 0. What it is — Path A (mechanical FFB steering)

The autopilot steers by applying **torque to the physical steering wheel** through the
game's own force-feedback path. It never overrides the steering input, so the driver
keeps full authority and can take the wheel back at any time.

```
hydros.setExternalForce(tau)
  -> FFBcalc: forceAtWheel = coefCurrent * (kveh * wheelDispl * kps + tau)
  -> smoothed, damped, softlocked, compressed, clamped to curForceLimit
  -> sendForceFeedbackFun(obj, FFBID, forceAtDriver, 0,0,0)
  -> wheel hardware turns -> input.state.steering.val changes
  -> hydros command chain -> steering beams -> road wheels
```

The **summing junction** (source-verified at `hydros.lua:213`, not a fit):

$$F_{wheel} = c_{cur}\,\big(k_{veh}\,\theta_W\,k_{ps} + \tau\big)$$

- $c_{cur}$ = `wheelFFBForceCoefCurrent` (≈30 parked, ≈300 at speed; step at `ffbSpeedFast=1.389 m/s`).
- $k_{veh}$ = `vehicleFFBForceCoef` = `v.data.input.FFBcoef * 1.2` (ETK `FFBcoef=10` → **12**; stock → 1.2).
- $k_{ps}$ = `wheelPowerSteeringCoef` = 1.
- $\theta_W$ = `wheelDispl` (wheel displacement).

**Command domain** is the *game wheel force* (0..10, what the wheel driver sees), not the
raw `externalForce`. `applyTau` divides by $c_{cur}$ so the gains are speed-independent.
`cfg.sign = -1`: a **positive** `externalForce` drives the wheel to **negative** steering
(the game's FFB is the road's reaction torque, so driving the wheel needs the opposite sign).

**Steering-only.** There is no throttle/brake layer (M4). The player drives speed by hand.

---

## 1. Units

- **Normalized lock units (L):** ±1 = ±(lock/2). At G29 900° lock, ±1 = ±450° of wheel.
- **Game force units (F):** 0..10 = the FFB hardware ceiling.
- Angles in radians internally; `maxWheelAngle` slider in degrees.

---

## 2. Servo control law (`servoStep`, runs at `cfg.servoHz` = 100 Hz)

The servo tracks a reference wheel position `S.ref` (produced by the navigation law, §3).

### 2.1 Error
$$e = S_{ref} - \theta_W, \qquad \dot e = S_{refRate} - \dot\theta_W$$
$\theta_W$, $\dot\theta_W$ come from the **filtered** wheel position (corner `posFilterHz`).
Deadband: $|e| < $`deadband` → $e=0$.

### 2.2 Road-force feed-forward (reaction cancellation)
The car's own steering reaction (caster self-centring, tyre scrub, column friction) is
reconstructed and cancelled:

$$F_{ff} = -\frac{F_{road}}{cfg.sign}\cdot f_{cancel}$$

where $F_{road} = \text{clamp}(src, \pm roadFMax)$ and `src` is either:
- **tap** (`roadFSrc=1`, default): the measured physics term `S.tapTerm` read at the
  summing junction via a read-only `hydros.testHook` — exact in the same domain our
  `externalForce` lands in, immune to the game's smoothing/damping/softlock/compression.
- **reconstruction** (`roadFSrc=0`): $F_{road}^{est} = F_{driver} - cfg.sign\cdot F_{cmd}$.
  Only an approximation once an FFB response-correction curve is loaded.

$f_{cancel}$ = `ffbCancel` while armed; `ffbCancelIdle` (independent) while disarmed
("power steering" — pure feed-forward, no PID, no windup, driver keeps authority).

### 2.3 PID + saturation + anti-windup
$$F_{raw} = k_p e + k_d \dot e + k_{ff}S_{refRate} + I + F_{ff}$$
$$F_{cmd} = \text{clamp}(F_{raw},\ \pm\, c_{limit}), \qquad c_{limit} = headroom\cdot curForceLimit$$
Conditional anti-windup (freeze the integral exactly when saturated):
$$I \leftarrow \text{clamp}\big(I + k_i\, e\, dt,\ \pm\, intMax\big) \quad \text{only if } k_i>0 \text{ and not saturated}$$

### 2.4 Slew limit + hand-off (`applyTau`)
$$\Delta = \text{clamp}(F_{cmd} - F_{prev},\ \pm\, slewMax\cdot dt)$$
$$F \leftarrow \text{clamp}(F_{prev} + \Delta,\ \pm\, c_{limit})$$
$$\tau = \frac{F}{\max(c_{cur},1)}, \qquad hydros.setExternalForce(cfg.sign\cdot\tau)$$

### 2.5 Safety gates (read directly, not inferred)
- `ffbGateReason()`: the real FFB gate is `FFBID >= 0 and playerInfo.anyPlayerSeated`
  (`hydros.lua:212`). While closed, `forceAtDriver` and `steering.val` both sit at 0 even
  though `curForceLimit`/`coefCurrent`/`realdt` look healthy — the "dead seam" signature.
- `realdtMax = 0.09 s`: a frame stall (unfocused window / pause) pins `curForceLimit≈0`;
  we refuse to hold a stale command across it.
- `dtMin/dtMax`: reject pathological physics dt (pause/reset/hitch).
- `release()` is the single exit for every non-actuating path and clears the integral.

---

## 3. Navigation steering law (`navStep`, called from `servoStep` when `nav.active`)

Pure-pursuit of the **baked lane path** (`nav.route`) with a **feed-forward + heading-trim**
law. There is deliberately **no cross-track term** — with a tuned look-ahead, pure-pursuit
already centres the car in steady state (the look-ahead chord shortens the path radius,
balancing tyre slip in a corner); a separate lateral controller only adds an unstable mode.

### 3.1 Pose
$$\theta_{car} = \text{atan2}(f_v.x,\ f_v.y) \quad (f_v = obj{:}getForwardVector();\ \texttt{getDirection()} \text{ is 180° off})$$
$$v = \sqrt{v_x^2 + v_y^2}$$

### 3.2 Speed-dependent look-ahead
$$\ell = \max\big(minLookahead,\ laK\cdot v^{\,laA}\big)$$
(`laK·v^laA` only when `v>0.05` and `laK>0`; at standstill $\ell = minLookahead$.)

### 3.3 Progress + target
- `progress = nearestOnRoute(pos)` — **3D** nearest point (z disambiguates corkscrews/bridges).
- Look-ahead point $P_\ell = lookAheadPoint(progress, \ell)$ (or the final point near the end).
- Target bearing: $\theta_{tgt} = \text{atan2}(P_{\ell,x}-p_x,\ P_{\ell,y}-p_y)$.
- Heading error: $e_h = \text{normalizeAngle}(\theta_{car} - \theta_{tgt})$.

### 3.4 Feed-forward (the proportional response)
$$ref_{FF} = s\cdot \text{clamp}\!\left(\frac{e_h}{\text{maxWheelAngle}_{rad}},\ \pm 1\right), \qquad s = steerSign = -1$$
A heading error of `maxWheelAngle` (front-wheel angle at full input) commands full lock.
This **is** the proportional term (gain $=1/\text{maxWheelAngle}_{rad}$), so there is no
separate heading-P.

### 3.5 Heading trim (PID-style, clamped to a trim band `hdMax`)
$$pid = \text{clamp}\Big(-k_{\beta}\,\sigma\, e_\beta \;-\; k_{\beta D}\,\sigma\,\dot{\hat e}_\beta \;+\; I_h \;+\; k_{d}\,\hat\omega,\ \pm\, hdMax\Big)$$
$$ref_{pid} = s\cdot pid$$

Term by term:

- **Sideslip feedback** (oversteer / ESC correction). Sideslip angle:
  $$e_\beta = \text{normalizeAngle}(\theta_{vel} - \theta_{car}), \qquad \theta_{vel}=\text{atan2}(v_x, v_y)$$
  Steers the nose back toward the velocity vector (where the car is actually going), catching
  the rear stepping out. The **negative** sign is because `pid` is multiplied by $s=-1$ below:
  a positive sideslip (velocity right of the nose, rear out in a left turn) → right steer.

- **Speed gate** $\sigma$ (`slipScale`) — $\theta_{vel}$ is degenerate near standstill:
  $$\sigma = \begin{cases} 0 & v \le slipSpdMin \\ \text{clamp}\!\big(\frac{v-slipSpdMin}{slipSpdFull-slipSpdMin},0,1\big) & \end{cases}$$
  (defaults 2 → 10 m/s; 0 at ≤2, 1 at ≥10, linear between.)

- **Sideslip-rate derivative** (phase lead; anticipates the tail stepping out, compensating
  actuator/tyre/servo delay):
  $$\dot e_\beta = \text{normalizeAngle}(e_\beta - e_\beta^{prev})/dt,\qquad
  \hat{\dot e}_\beta \mathrel{+}= \alpha_2(\dot e_\beta - \hat{\dot e}_\beta)$$
  Carries the **same sign** as the sideslip P (both steer toward the velocity vector).

- **Yaw-rate D** (derivative-on-measurement, `dMode=1` default). Differentiates the **car's
  own yaw rate**, not the heading error, so it cannot receive the reference-derivative kick
  at route-vertex boundaries (the baked path is only chamfered, so $d\theta_{tgt}/dt$ steps there):
  $$\omega = \text{normalizeAngle}(\theta_{car} - \theta_{car}^{prev})/dt,\qquad
  \hat\omega \mathrel{+}= \alpha(\omega - \hat\omega)$$
  `dMode=0` reverts to legacy D-on-error $\dot e_h$.

- **Heading integral** $I_h$ on $e_h$ (anti-windup, clamped to `hdIntMax`).

- **Low-pass on both derivatives** (one shared corner `hdDerivHz`):
  $$\alpha = \alpha_2 = 1 - e^{-dt\cdot 2\pi\cdot hdDerivHz}$$
  Raise `hdDerivHz` toward 100 Hz for an essentially raw derivative; the yaw-rate damper must
  **pass** the ~0.5–1 Hz weave it damps, so a low corner (1 Hz) filters the weave away.

> **Sign note (verified):** the sideslip-rate D **reinforces** the yaw-rate D, it does not
> cancel it. $\dot e_\beta = \dot\theta_{vel} - \dot\theta_{car}$; the $-\dot\theta_{car}$ part
> has the same sign as the yaw-rate damper's $-\omega_{car}$ in `pidRef` — both steer the nose
> back against the rotation. The extra $+\dot\theta_{vel}$ part is the genuine new phase lead.

### 3.6 Combine + apply
$$ref = \text{clamp}(ref_{FF} + ref_{pid},\ \pm\, maxRef), \qquad maxRef = 0.95$$
(0.95 keeps the command below the G29 hardware endstop so it never slams and oscillates
against it.) Heading integral anti-windup: integrate $e_h$ only while `ref` is not saturated.
**No reference filter** — `S.ref = ref` directly; the servo's `slewMax` + wheel inertia ramp it.

---

## 4. Route bake (`routeBuilder.lua`, port of `generate_route.py`)

The game exposes **no lane-offset line**, so the coarse nav route (road **centerline**,
`core_groundMarkers.routePlanner.path`) is baked **once per destination change** into a
detailed lane-offset + chamfered path, then pure-pursued. **Never per-frame** (per-frame
re-rooting was the old churn bug).

Pipeline (`routeBuilder.build(route, opts)`):
1. **Nearest-node match** each coarse point to a graph node (`matchMax = 0.05`).
2. **Node-type classifier**: ROAD / LANE_ADJ / JUNCTION / END.
3. **Junction `lane_choice`** — pick the through lane across a junction.
4. **Per-node lane-center offset**: lane width $laneW=(r_1+r_2)/laneCount$, offset along the
   geometric-**right** normal $(dy,-dx)$ of travel; drive side from `mapmgr.rules.rightHandDrive`
   (west_coast_usa `false` → drive on the RIGHT).
5. **Iterative chamfer** sharp corners (`minTurnAngleDeg=50`, `minTurnRadius=5`).
6. **Prepend the true START** (car / routePlanner origin) and **append the true DESTINATION**
   (each deduped within 0.1 m). Both ends are re-added because node-matching drops the
   interpolated car/destination points (they sit a few-to-27 m off the graph). The START
   prepend is **required** so the look-ahead selector tracks from the car, not from a point
   already down the route.

**`flipLanes`** (correctness-critical): orienting the `lanes` string to travel must **reverse
order AND swap `+`/`-`**. A plain reverse leaves `+` marking the oncoming lanes on
against-canonical edges → the offset lands on the wrong side (the DR668 / South Belasco bug).

---

## 5. Tuning knobs (cfg ↔ slider ↔ jbeam default)

All knobs are live tuning sliders (jbeam `autopilot.jbeam`, part `autopilot_unit`, slot
`licenseplate_design_2_1`), mapped into `cfg` via `TUNE_MAP` and read live by `navStep`/`servoStep`
(5 Hz poll, no respawn). Keep **cfg block**, **jbeam `default`**, and **TUNE_MAP** in step —
a committed vehicle config carrying old values silently wins over the file defaults.

### Servo
| cfg key | slider | unit | default | range |
|---|---|---|---|---|
| `kp` | `$ap_kp` | F/L | 50 | 0–100 |
| `kd` | `$ap_kd` | F/L/s | 5 | 0–10 |
| `ki` | `$ap_ki` | F/L·s | 30 | 0–100 |
| `intMax` | `$ap_imax` | F | 8 | 0–10 |
| `ffbCancel` | `$ap_ffb` | % | 70 | 0–100 (÷100) |
| `ffbCancelIdle` | `$ap_ffbi` | % | 0 | 0–100 (÷100) |
| `forceMax` | `$ap_fmax` | F | 10 | 0–10 |
| `posFilterHz` | `$ap_filt` | Hz | 20 | 1–30 |
| `slewMax` | `$ap_slew` | F/s | 150 | 1–150 |
| `pidTrack` | `$ap_pid` | % | 0 | two-stop switch |

### Navigation
| cfg key | slider | unit | default | range |
|---|---|---|---|---|
| `maxWheelAngle` | `$ap_maxwa` | deg | 45 | 5–90 |
| `minLookahead` | `$ap_minla` | m | 5 | 2–40 |
| `laK` | `$ap_lak` | m/(m/s)^a | 2.0 | 0–5 |
| `laA` | `$ap_laa` | exp | 0.8 | 0.2–2.0 |
| `hdKslip` | `$ap_hdslip` | L/rad | 0.2 | 0–5 |
| `hdKslipD` | `$ap_hdslipd` | L·s/rad | 0.2 | 0–5 |
| `hdKi` | `$ap_hdki` | L/(rad·s) | 0 | 0–2 |
| `hdKd` | `$ap_hdkd` | L·s/rad | 0.1 | 0–5 |
| `hdDerivHz` | `$ap_dhz` | Hz | 100 | 0.1–100 |
| `hdMax` | `$ap_hdmax` | L | 0.9 | 0.05–1.0 |
| `dMode` | `$ap_dmode` | mode | 1 | 0=err / 1=meas |

cfg-only (not sliders, never touched by the poll): `slipSpdMin=2`, `slipSpdFull=10`,
`maxRef=0.95`, `hdIntMax`, `steerSign=-1`, `sign=-1`, `headroom=1.0`, `servoHz=100`,
`physicsTap=1`, `roadFSrc=1`, `roadFMax=6`, `deadband=0.0015`, `realdtMax=0.09`.

---

## 6. Console API (vehicle VM, Ctrl+~)

Servo: `autopilotCtl.wiggle(a,f,s)`, `.step(v)`, `.hold(v)`, `.disarm()`,
`.tune(kp,kd,kff,forceMax,slewMax,ki,intMax,ffbCancel,ffbCancelIdle)`, `.metrics()`,
`.record(bool)`, `.tap(bool)`, `.sliders()`, `.menuSync(bool)`.

Navigation: `autopilotCtl.setRoute(...)`, `.navigate(bool)`, `.toggleDrive()`,
`.navBake(on)`, `.exportRoute([name])`, `.navStatus()`, `.navTune(...)`,
`.navTune2(maxWheelAngle,minLookahead,laK,laA,hdKslip,hdKi,hdKd,maxRef,hdKslipD)`,
`.navDamp(dMode,hdDerivHz,hdMax,hdIntMax)`, `.navTrace(on)`, `.viz(on)`.

GE: `autopilotNav.push()/pushAndEngage()/requestRoute()/toggleDrive()`.
Keybind **U** = toggle autodrive.

---

## 7. Key files

- `lua/vehicle/controller/autopilot/autopilot.lua` — servo + navigation (bake, navStep, console).
- `lua/vehicle/controller/autopilot/routeBuilder.lua` — offline route bake (port of `generate_route.py`).
- `generate_route.py` — offline reference implementation, kept in sync with `routeBuilder.lua`.
- `lua/ge/extensions/autopilotNav.lua` — GE route watcher.
- `scripts/autopilot_probe/modScript.lua` — startup entry (`_G.autopilotToggle`).
- `lua/ge/extensions/core/input/actions/autopilot.json` + `settings/inputmaps/keyboard_autopilot.json` — keybind U.
- `vehicles/common/autopilot.jbeam` — the part + tuning sliders.
- `ref/` — offline data exports + column dictionary (`export_README.md`).
