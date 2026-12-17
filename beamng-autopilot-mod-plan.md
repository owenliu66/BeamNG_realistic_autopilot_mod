# BeamNG.drive "Autopilot Controller" Part — Development Plan

**Goal:** a vehicle part, installable on essentially any vehicle, that lets you pick a destination and drives the car there by **applying torque to the steering wheel** (so the on-screen wheel turns and your force-feedback wheel is physically dragged along), rather than by handing control to BeamNG's built-in AI driver.

**Author:** plan prepared 2026-12-15. BeamNG facts below are sourced from official BeamNG documentation, the BeamNG v0.39 release notes, and the community API reference at rls.studio. Items marked **[VERIFY]** must be confirmed against *your* installed build in Phase 0 — BeamNG's internals change between versions.

---

## 1. The one architectural decision that matters

BeamNG's built-in AI (`AI` / `Traffic` / `aigent`) drives by **injecting input values** — it writes steering/throttle/brake into the vehicle's input pipeline, which is why it "overrides" you. That is the path you explicitly do *not* want.

What you want is a **physical actuator in the steering column**:

```
path follower  →  desired wheel angle θref
                          ↓
        torque law  τ = Kp(θref − θw) + Kd(θ̇ref − θ̇w) + τff
                          ↓
        τ applied to the steering-wheel degree of freedom
                          ↓
   ┌──────────────────────┴──────────────────────┐
   ↓                                            ↓
rack moves → car steers            FFB torque → your wheel base
(in-game physics)                 → physical wheel rotates
                                 → BeamNG reads the new angle back
```

That last loop is real and observed in BeamNG: users with direct-drive bases report the wheel being physically dragged by FFB ("wheel turns by itself", FWD-understeer self-steer threads on the BeamNG forums and Reddit). So the "real self-driving car" behaviour you describe is achievable, with caveats in §7.

BeamNG's steering is **not** a simple angle input. The relevant machinery:

| Layer | Module / file | Role |
|---|---|---|
| Input | `lua/vehicle/input.lua` | raw axes → smoothed `electrics.values.steering` (−1…1), driving assists |
| Bus | `lua/vehicle/electrics.lua` | `electrics.values.steering`, `steering_input`, `wheelspeed`, `airspeed`, … |
| **Steering + FFB** | **`lua/vehicle/hydros.lua`** | hydros + **torsion hydros** (steering column/rack), 2 kHz `update()`, **FFB torque calculation**, soft-lock stops, `forceAtWheelNorm`, `forceAtDriverNorm`, `wheelFFBForceLimit` |
| Powertrain | `lua/vehicle/powertrain.lua` + devices | includes **Generic Torque Provider**, **Electric Servo**, **Torsion Reactor**; base device exposes `outputTorque1`, `inputAV`, `:setExternalTorque()` |
| Controllers | `lua/vehicle/controller/*.lua` | stock "vehicle controller" system (CMU, sensor hub, ESC/TCS supervisors, power-steering controller) |

**Consequence:** `hydros.lua` is the module to live in / hook. It is where both the *rack* and the *torque the driver feels* are computed. `hydros.setExternalForce(force)` already exists as an injection point for "an external force into the FFB calculation", and `hydros.enableVirtualWheel(enabled, angleFun, sendFun)` exists for a software-simulated wheel. **[VERIFY]** the exact signatures and whether a torque (not position) can be applied to the steering torsion hydro on your build.

---

## 2. Making the part installable on *every* vehicle

BeamNG parts are JBeam components identified by `slotType`. A part whose `slotType` matches an **existing stock slot** shows up as an alternative option in that slot for every vehicle that has it — no per-vehicle files needed.

The proven community pattern (ADAS+ / "Driver Assistance System Plus", which installs ADAS ECUs on vanilla *and* modded vehicles) hijacks the **license-plate design** slot:

```json
// vehicles/common/autopilot_ecu.jbeam
{
  "autopilot_ecu": {
    "information": { "authors": "you", "name": "Autopilot Controller ECU", "value": 1500 },
    "slotType": ["licenseplate_design_1_1", "licenseplate_design_2_1", "licenseplate_design_2_2"],
    "slots": [
      ["type", "default", "description"],
      ["autopilot_actuator", "autopilot_actuator", "Steering torque actuator"],
      ["autopilot_gps",     "autopilot_gps",     "Navigation receiver"]
    ]
  }
}
```

- `slotType` may be a **table**, so one part can serve several stock slot names. **[VERIFY]** the real license-plate slot names per vehicle family in Phase 0.
- Trade-off: the slot is exclusive — installing the ECU replaces that vehicle's license-plate design. ADAS+ accepts this; you can mitigate by choosing a slot that is cheap to sacrifice, or by shipping a "cosmetic plate + ECU" combined part.
- A part with **no nodes/beams** (pure `information` + `slots`) is free: no physics cost, no deformation risk.
- Detection from Lua: check whether the part is equipped (`v.data` / config query / `electrics` flag set by the part) before running the controller.
- Optional convenience: ship `.pc` configs, and/or a Game-Engine Lua hook that auto-selects the part on vehicle spawn so the user never has to open the parts menu. **[VERIFY]** the config-patching API in Phase 0.

---

## 3. Recommended architecture (four decoupled layers)

```
┌────────────────────────────────────────────────────────────────┐
│ L4  UI / destination picking                                   │
│     ImGui panel (fastest to iterate) or CEF app (polished)     │
│     click-to-set-waypoint, route preview, engage/disengage     │
├────────────────────────────────────────────────────────────────┤
│ L3  Guidance: route + path follower                            │
│     reuse the level's AI navigation graph for the ROUTE        │
│     own controller for the TRACKING (Pure Pursuit / Stanley)   │
├────────────────────────────────────────────────────────────────┤
│ L2  Actuation: torque law + arbitration + safety               │
│     steering torque into hydros; throttle/brake via electrics  │
│     driver-override detection, e-stop, watchdog                │
├────────────────────────────────────────────────────────────────┤
│ L1  Part (JBeam): ECU + actuator + sensor slots                │
│     gates everything; optional physical actuator device        │
└────────────────────────────────────────────────────────────────┘
```

**Route planning — do not write your own.** Every BeamNG level ships an AI navigation graph (the same one `AI`/`Traffic` use). Reuse it for the route, then throw the AI's *control* away and keep only the *path*. ADAS+ does exactly this for Lane Centering ("tracks lane geometry and AI navigation data"). Modules to inspect in Phase 0: `aiNavigation`, `aigent`, `scriptai`, `traffic`, and the GE-side `AI` extension.

**Path follower (your control problem, and the fun part):**

Pure-pursuit lateral form, with lookahead $L_d = \max(L_{\min}, k_v v)$:

$$a_{y,\text{ref}} = \frac{2 v^2 \sin\alpha}{L_d}
\quad\Rightarrow\quad
\delta_{\text{ref}} = \frac{2 L_d \sin\alpha}{L^2}\,L \;(\text{bicycle model}),
\qquad \theta_{w,\text{ref}} = G_{\text{steer}}\,\delta_{\text{ref}}$$

Stanley (good on loose surface / large heading error):

$$\delta = \psi_e + \tan^{-1}\!\frac{k\,e_y}{v_x}$$

Then the **wheel-angle → torque** loop, which is what makes this a torque actuator rather than an angle command:

$$\tau_d = J_w \ddot\theta_{\text{ref}} + b\,\dot\theta_{\text{ref}} + K_p(\theta_{\text{ref}}-\theta_w) + K_d(\dot\theta_{\text{ref}}-\dot\theta_w) + \tau_{\text{rack}}$$

with $\tau_{\text{rack}}$ the feedforward from measured rack torque (`hydros.forceAtWheelNorm` scaled), clamped to $\pm\tau_{\max}$ and rate-limited. $J_w, b, G_{\text{steer}}$ become per-vehicle tuning variables (JBeam variables or a per-vehicle Lua parameter file, ADAS+ style).

---

## 4. Mod file layout

```
autopilot_mod/
├── mod.json                        # metadata: name, version, image
├── modScript.lua                   # GE Lua: registers extensions, hooks vehicle load
├── vehicles/common/
│   ├── autopilot_ecu.jbeam         # slotType hijack + child slots
│   ├── autopilot_actuator.jbeam
│   └── autopilot_gps.jbeam
├── lua/vehicle/extensions/
│   └── autopilot/
│       ├── extension.lua           # entry point, part-presence gate, lifecycle
│       ├── actuator.lua            # torque law, hydros/powertrain interface   ← core
│       ├── follower.lua            # Pure Pursuit / Stanley
│       ├── route.lua               # AI nav-graph route query + tracking index
│       ├── safety.lua              # override detect, e-stop, watchdog
│       ├── telemetry.lua           # CSV/UDP logging for tuning
│       └── params/<vehicle>.lua    # per-vehicle J_w, b, G_steer, τmax
├── lua/ge/extensions/autopilotUI/
│   └── main.lua                    # ImGui panel, waypoint picking, debug draw
└── ui/modules/apps/Autopilot/      # optional later: polished CEF app
```

Install location (user folder): `%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods\` — zip it, or use `mods\unpacked\` for development so edits survive a Lua reload (`Ctrl+Shift+L` style reload / `reloadLua()`).

---

## 5. Milestones

| # | Deliverable | Acceptance test | Est. |
|---|---|---|---|
| **M0** | **Instrumentation / ground truth.** Read the live `hydros.lua`, `input.lua`, a stock vehicle's `hydros`/`steering` JBeam sections on *your* build. Dump the steering torsion-hydro CID, `steeringRange`, ratio, FFB path. | A written note: exact function + signal names we will drive, and the answer to "can I apply torque to the wheel DOF, yes/no, via what" | 1–2 h (with me driving via MCP) |
| **M1** | Mod skeleton + part visible in the parts menu on 3 test vehicles (one FWD, one RWD, one truck) | Part installs, no console errors, vehicle unchanged | 2–3 h |
| **M2** | **Torque-only steering, no autopilot.** Key bound to "wiggle": apply a sinusoidal τ to the wheel; on-screen wheel oscillates, FFB reproduces it on your hardware | You can feel the wheel being driven with hands off; log θ_w tracks τ through the plant | 3–5 h |
| **M3** | Telemetry + plant identification. Log τ, θ_w, θ̇_w, v, a_y. Fit $J_w, b$ and measure the effective loop gain of your wheel base | Bode/Nyquist-ish plot of τ→θ_w; chosen $K_p,K_d$ with ≥ 45° phase margin | 3–4 h |
| **M4** | Speed control (throttle/brake via electrics or the vehicle controller's input path) + gear handling | Car holds a target speed to ±2 km/h on a straight, stops on demand | 2–3 h |
| **M5** | Route following with the wheel-angle loop closed: fixed route, no destination UI | Car completes a 2 km loop, lane-centred, |e_y| < 0.5 m, no oscillation | 4–8 h |
| **M6** | Destination picking + routing on the AI nav graph, route preview drawn in-world | Click a point → route drawn → car drives there from standstill | 4–6 h |
| **M7** | Safety & arbitration: driver override (torque/angle disagreement), e-stop key, collision/rollover abort, graceful disengage | Hands-off, wheel-free driving is the default; any input wins instantly | 3–5 h |
| **M8** | Polish: CEF UI, per-vehicle tuning presets, save/load state, mod packaging | Works across level reloads and Lua reloads | ongoing |

Total to a convincing M6 demo: roughly **20–35 focused hours** for a first-time BeamNG modder, much of it Lua/JBeam syntax learning curve.

---

## 6. Known risks and how to de-risk

1. **Torque path may not be exposed on the wheel DOF.** Fallback ladder: (a) `hydros.setExternalForce` + torsion-hydro torque; (b) a powertrain **Generic Torque Provider / Electric Servo** coupled to the steering column node in JBeam (physically the most honest — it *is* an EPS motor); (c) `hydros.enableVirtualWheel` with your own angle/torque simulation; (d) last resort: blend a commanded angle, clearly labelled as non-physical.
2. **Your physical wheel may not follow.** Consumer gear varies hugely: a 3 Nm belt/gear wheel will just resist; a 15–25 Nm direct-drive base with low damping will be dragged. Mitigations: raise FFB strength, reduce wheel damping in BeamNG's FFB options, and (honestly) accept that the *in-game* wheel is the authoritative one.
3. **FFB saturation.** `wheelFFBForceLimit` (default 10) clips your torque command. Tune it or your actuator saturates invisibly.
4. **Two actuators fighting** (you + autopilot) → limit-cycle oscillation. Solve with a torque-based *impedance* law (low $K_p$, damping $K_d$, explicit compliance) rather than stiff position control, plus a disagreement detector that disengages.
5. **Per-vehicle variance.** Steering ratio, rack limits, power steering assist, and hydro layout differ per vehicle. Ship per-vehicle parameter files; make the defaults conservative.
6. **Version churn.** BeamNG breaks mod APIs between releases (0.39 changed at least the screenshot entry point). Pin your target version; keep a compatibility shim file.
7. **Multiplayer (BeamMP)** is out of scope; the AI/traffic APIs behave differently there.

---

## 7. How I can help — and the plugin question

### Yes: there are MCP bridges that give me live access to the running game

| Option | What it is | Endpoint | What it gives me | Fit for this project |
|---|---|---|---|---|
| **A. BeamNG's built-in MCP server** (official, since **v0.39**: *Options → Advanced → Enable MCP server*) | Native, no mod | `http://127.0.0.1:29292/mcp` | ~53 reviewed actions: scene/vehicle/terrain inspection, camera poses, inline screenshots, physics pause/step/speed, spawn/teleport/recover, UI messages, debug shapes. **No arbitrary Lua.** | Good for visual QA and deterministic stepping; not enough to inspect `hydros.lua` |
| **B. `DasSheep/BeamNG-MCP`** — pure-Lua MCP mod, GPL-3, tested on 0.39.x | Drop a zip in `mods\`, server runs inside the game's GE Lua VM | `http://127.0.0.1:23512/mcp` | **`lua_eval`, `vehicle_lua_eval`, `inspect_lua`, `get_lua_source`**, live globals, `read_lua`/`observe_lua` (sample a value over time), vehicle state/powertrain/tuning/config, part install, damage, levels, screenshots, console logs. 39 tools | **Best fit.** This is exactly the M0 tool: I can read the game's own Lua source and probe live steering values while you drive |
| **C. `eric-rolph/beamng-mcp`** — Python MCP + BeamNGpy + GELua WebSocket bridge | Heavier, autonomy-oriented | stdio or loopback HTTP | 75 tools: scenarios, traffic, sensors (lidar/radar/camera/GPS/IMU), road-network queries, **mod scaffold/validate/pack/install**, safety-lease autonomy loop, deterministic stepping | Best if you later want a full autonomy test harness; overkill for M0–M6, and retail-Drive support is labelled experimental |
| **D. `rlsstudios.dev/api/mcp`** — docs-only MCP | Remote, read-only | `https://rlsstudios.dev/api/mcp` | Semantic search over the BeamNG Lua API reference | Cheap, zero risk, useful in any session |

Security note on B: it can execute arbitrary code in your game. It binds `127.0.0.1` only and rejects non-loopback `Origin`/`Host`; enable the bearer token before any tunnel/LAN exposure. Don't expose it.

### What I bring without any plugin
- **File system in my workspace:** I can author the whole mod (JBeam + Lua + `mod.json`), keep it in a git-friendly folder, and hand you a zip. I cannot read your game install from here (my file access is sandboxed to the workspace), so either you copy a few stock files in (e.g. `vehicles/etk800/*.jbeam`, `lua/vehicle/hydros.lua` from the game's zips) or we use option B and I read them live.
- **Python (NumPy/SciPy/SymPy + Matplotlib):** controller design and validation — fit $J_w,b$ from your logged τ/θ data, tune $K_p,K_d$ against a phase-margin target, simulate the closed loop (Pure Pursuit + bicycle model + wheel torque plant) *before* it touches the game, and plot your logs.
- **Log analysis:** parse the CSV/UDP telemetry our mod emits, produce per-run comparisons, catch oscillations and saturation.
- **Docs research with citations**, and code review of the Lua (BeamNG Lua has sharp edges: FFI access, `update` vs `updateGFX` vs `updateGFXLastStage` ordering, `initLastStage` for cross-module wiring).

### Command line
- BeamNG ships an interactive Lua console: `Bin64\console.x64.exe` (also `console.x64.exe cmd "print(1+1)"` or `console.x64.exe script.lua`) — handy for one-off pokes without a bridge.
- Launch flags (e.g. `-cefdev` for CEF DevTools with option B) and the developer-tools "beamngpy server" socket (port 64256, the BeamNGpy remote API) are available; the remote API is officially supported for **BeamNG.tech**, experimental on retail Drive.

---

## Addendum — M0 completed live on 0.41 (supersedes parts of §2–§3)

M0 was executed through the MCP bridge on 0.41 / gridmap_v2 / ETK 844. Full contract: **`m0-findings-verified.md`**. Corrections and confirmations:

* **Confirmed:** `hydros` is the universal actuation path — the ETK 844 has **no** powertrain steering devices at all, so the EPS/torque-provider blocks are model-specific and cannot be relied on.
* **Confirmed:** `hydros.setExternalForce(force)` is a **single scalar** injected inside `FFBcalc` as `coefCurrent · (12 · wheelDispl · powerSteeringCoef + externalForce)`, i.e. before the speed-dependent coefficient. `hydros.enableVirtualWheel(on, angleFun, sendFun)` is the supported seam; the engine already installs **hardware-backed** angle/send functions when a wheel is connected, and those are unreadable upvalues — taking over means supplying both (forward to `obj.sendForceFeedback`).
* **Corrected:** the road wheels do **not** mechanically follow the physical wheel. The beam target (`h.state`) tracks the *commanded* signal (`electrics.values.steering_input` → `h.cmd`); the physical beam deformation only appears as the feedback term of the FFB force. Therefore the earlier "Mode FEEL vs Mode DRIVEN" pair is replaced by **Path A** (mechanical: passthrough angle + `externalForce` servo, car follows the wheel) and **Path B** (electronic: override the angle function so the beams track our reference, plus an `externalForce` PD servo so the wheel still turns). Path B is the recommended default — it does not depend on the G29's ~2 Nm beating the stock FFB spring (≈1.4 FFB-units per degree of lag at parking speed, saturating near 7°).
* **Part→code mechanism found:** a jbeam `controller` section entry (`{name, fileName}`) makes the vehicle VM `rerequire("controller/" .. fileName)` and call `init(data)`, then `update` at physics rate / `updateGFX` at frame rate. Zero nodes/beams → no physics cost.
* **Slots on ETK 844:** `licenseplate_design_2_1` (universal hijack family) and `etk800_mod` ("Additional Modification").
* **Hard constraint:** `if ai.isDriving() then wheelFFBForceCoefCurrent = 0` — the built-in AI must never be driving, or FFB (and therefore the wheel's motion) goes dead. The VLUA `ai` module's path functions (`setPath`, `spanMap`, `dumpCurrentRoute`) are still attractive for *routing only*.
* **Probe mod:** the GE `scripts/autopilot_probe/modScript.lua` loads correctly; the VLUA extension did not (vehicle Lua auto-loads `lua/vehicle/extensions/auto/`). `obj:getName()` does not exist on 0.41. The probe is now redundant — delete it, keep `ref/`.

---

## Sources
- BeamNG.drive v0.39 release notes — "Tools: MCP Server can be enabled under Options > Advanced > Enable MCP server… allows external tools and LLM agents to query and control the simulator." (beamng.com)
- Official docs: *The part/slot system* (slotType, slots, config files, reusable parts) — documentation.beamng.com
- Community API reference (rls.studio): `hydros` (torsion hydros, FFB calculation, `setExternalForce`, `enableVirtualWheel`, `forceAtWheelNorm`, `wheelFFBForceLimit`), `input`, `electrics` (`steering`, `steering_input`), `powertrain` device catalogue (Generic Torque Provider, Electric Servo, Torsion Reactor, base-device `outputTorque1`/`setExternalTorque`), `controller/drivingDynamics` (CMU, sensor hub)
- `DasSheep/BeamNG-MCP` (GitHub) — in-game pure-Lua MCP server, tool list, install path, security model
- `eric-rolph/beamng-mcp` (GitHub) — native MCP endpoint `127.0.0.1:29292/mcp`, BeamNGpy baseline, mod scaffold/pack tooling
- `hltdev8642/BeamNG-ADAS-plus` (GitHub) — license-plate-slot hijack for "installable on any vehicle", per-vehicle `parameters.lua` pattern, AI-navigation reuse
- `adam10603/BeamNG-Advanced-Steering` (GitHub) — open-source example of replacing BeamNG's steering-input processing
- BeamNG forum / Reddit threads on FFB physically turning real wheels ("wheel turns by itself", FWD understeer self-steer, Guide to FFB)
