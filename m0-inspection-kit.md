# M0 — Steering-Interface Inspection Kit (BeamNG.drive 0.41)

Purpose: establish the ground truth we will code against, before writing a line of the autopilot. Everything below is scoped to your setup: **BeamNG 0.41** (released today) + **Logitech G29**.

---

## 0. Version notes for 0.41

- 0.41 is a **content update** (Hirochi Starlander, WL-40 mast, Mobile Car Crusher trailer, North Cascades map). Its *Input & Force Feedback* section only adds default configs for the RevoSim Lite DD and Moza R5/R5S Pro bases — **no FFB or steering API changes listed**. Good: our target is stable.
- The **official MCP server** has existed since 0.39 (*Options → Advanced → Enable MCP server*, default `http://127.0.0.1:29292/mcp`), so it is available to you.
- `DasSheep/BeamNG-MCP` v0.1.0 is **tested on 0.39.x**. On 0.41 it will probably work (it is plain Lua on bundled `copas`/`luasocket`), but the screenshot entry point changed in 0.39 and other APIs may have drifted. Treat it as "install, test, patch if needed" — if it breaks, Routes B and C below still get us the answers.

---

## 1. The G29 changes the design — decide this now

The G29 is a **~2 Nm geared** base with **900° of travel, physical end stops, and a potentiometer that reports absolute angle**. Consequences:

| Property | Effect on the autopilot |
|---|---|
| ~2 Nm peak, geared friction | It **can** be dragged by injected FFB torque (people do get self-steering on G29-class wheels), but slowly, coarsely, and against the road-feel torque already on the bus |
| Absolute angle readout | BeamNG's steering command **is** your physical wheel position. If the wheel doesn't move, the car doesn't steer |
| 900° end stops | Vehicles whose in-sim wheel range exceeds 900° (trucks, some vans) cannot be fully steered through the hardware loop |
| `wheelFFBForceLimit` (default 10) | Clips the sim-side force sum; your actuator command saturates invisibly if you ignore it |

**Design decision: dual-path actuation with an explicit mode switch.**

- **Mode FEEL (default, works on the G29).** The mod owns an internal *virtual* steering-wheel state (inertia $J_w$, damping $b$) driven by the autopilot torque law. That state commands the rack, so the car and the on-screen wheel turn. The same torque is injected into the FFB sum, so your G29 pushes back / gets dragged and you *feel* the actuator. If you grab the wheel, your measured angle diverges from the virtual state → override detected → blend to you.
- **Mode DRIVEN (ideal on a direct-drive base).** No virtual state: the injected torque *is* the command path, and the physical wheel angle closes the loop. This is the "real car" behaviour. We keep it as an option and tune it for DD wheels.

In both modes the torque law is identical; only the plant differs. That keeps M2–M5 hardware-independent and testable.

---

## 2. The eight facts M0 must produce

| # | Fact | Why it matters | How we get it |
|---|---|---|---|
| 1 | Exact `hydros.lua` function list and signatures on 0.41 (`setExternalForce`, `enableVirtualWheel`, `onFFBConfigChanged`, `setFFBConfig`, …) | Our actuator hooks here | Route B (read the real file) |
| 2 | The steering **torsion hydro** / rack hydro entries of a stock car: `bcid`, base nodes, `cmd`, `state`, min/max | Whether torque can be applied to the column, and where the angle limits are | Route C probe |
| 3 | How the player's wheel angle becomes `electrics.values.steering` (input filter, `steeringRange`, ratio) | Reading the true wheel angle for the feedback loop | Route B + C |
| 4 | The FFB signal path: `forceAtWheelNorm`, `forceAtDriverNorm`, `curForceLimitNorm`, `wheelFFBForceLimit`, and what units `setExternalForce` expects | Injecting our torque without fighting the limiter | Route B + live probe |
| 5 | Whether a powertrain node exists for the steering wheel, and whether `Generic Torque Provider` / `Electric Servo` can be coupled to it in JBeam | The physically-honest EPS-motor fallback | Route B (vehicle jbeam) + C |
| 6 | Real stock `slotType` names for the license-plate slot family | Making the part installable on every vehicle | Route B (vehicle jbeam) |
| 7 | The level AI navigation graph API (`aiNavigation`, `aigent`, `traffic`) for route queries | Destination → route without writing our own planner | Route A/C (GE Lua) |
| 8 | Steering ratio and wheel-angle range per test vehicle | Converting road-wheel angle → wheel angle for the reference | Route C probe |

---

## 3. Three routes — run B and C today, A when convenient

### Route B — copy four game files to me (fastest, zero risk, version-exact)

From your install folder (Steam default: `C:\Program Files (x86)\Steam\steamapps\common\BeamNG.drive\`):

1. `gameengine.zip` → extract `lua/vehicle/hydros.lua`, `lua/vehicle/input.lua`, `lua/vehicle/main.lua`
   (`main.lua` shows the physics/graphics step order — I need it to place the torque loop correctly)
2. `vehicles\etk800\` → the `*main*.jbeam` plus any `suspension*.jbeam` / `wheel*.jbeam` (they contain the `hydros`, `torsionbars` and `slots` sections)

Drop them anywhere in my workspace (`...\Strata\tooling\workspace\outputs\`) and tell me. I will read the actual 0.41 source and produce the **steering interface contract** — exact call, units, limits, and the injection point — with line references.

### Route C — install the probe mod (live runtime values)

I wrote a throwaway diagnostic mod: `outputs\autopilot_probe\`. Install it as an unpacked mod:

```
copy /E "outputs\autopilot_probe" "%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods\unpacked\autopilot_probe"
```

Then: start the game, spawn the **ETK 800**, wait ~5 s, and the probe writes `autopilot_probe_report.txt` into your BeamNG user folder (it also prints the path to the console). Send me that file. It only *reads* tables and never touches physics, so it is safe.

### Route A — the MCP bridge (best long-term, do it once)

1. Download `beammcp.zip` from `DasSheep/BeamNG-MCP` releases → drop it **unextracted** into `%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods\` → enable in the Mod Manager.
2. Add an HTTP MCP server in my settings: `http://127.0.0.1:23512/mcp`.
3. Also add the docs server (free, no risk): `https://rlsstudios.dev/api/mcp`.
4. Keep it loopback-only; enable its bearer token before any tunnel/LAN exposure.

With it connected I can run `get_lua_source hydros`, `inspect_lua`, `vehicle_lua_eval`, and `observe_lua` myself — M0 becomes a 30-minute interactive session instead of a file round-trip, and it stays useful for every later milestone.

---

## 4. Dev-loop cheatsheet (official, from the Virtual Machines doc)

BeamNG runs **three isolated VMs**; our mod spans two of them:

| VM | Code location | Rate | Hot reload |
|---|---|---|---|
| **VLUA** (vehicle) | `lua/vehicle/` | physics 2000 Hz (`onPhysicsStep`) or graphics step | select vehicle with `Tab`, then `Ctrl-R`; all vehicles `Ctrl-Shift-R` |
| **GELUA** (game engine) | `lua/ge/` | graphics rate / UI rate | `Ctrl-L` |
| **UI** (CEF) | `ui/` | ~30–60 fps | `F5` |

- **Torque loop → VLUA** (needs the 2 kHz physics step; a graphics-rate control loop will be jerky and unstable).
- **Route planning, UI, destination picking → GELUA.**
- Cross-VM transport (documented): `be:getPlayerVehicle(0):queueLuaCommand('...')` (GE→vehicle), `obj:queueGameGameEngineLua` → correct name is `obj:queueGameEngineLua('...')` (vehicle→GE), and for bulk data the **mailbox**: `be:sendToMailbox("autopilot/route", data)` in GE, `obj:getLastMailbox("autopilot/route")` in VLUA. Mailbox is the right choice for streaming waypoints; queues are for one-shot commands.
- The graphics update rate is **guaranteed ≥ 20 Hz** (the sim slows down instead of dropping below it) — a useful floor for our control math.

---

## 5. M0 exit criteria

A one-page **steering interface contract** containing: the exact function/signal we drive, its units and limits, the FFB injection point and how `wheelFFBForceLimit` interacts with it, the per-vehicle steering ratio and wheel range for three test vehicles, the license-plate `slotType` names, and the nav-graph query entry point. Once that exists, M1 (part in the menu) and M2 (torque wiggle) are straightforward.
