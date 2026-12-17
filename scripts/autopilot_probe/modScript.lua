-- ============================================================================
--  autopilot_probe / scripts/autopilot_probe/modScript.lua   (GE / GELUA)
--
--  Thin game-engine side of the autopilot mod. The actuator lives in the
--  vehicle VM as a controller (lua/vehicle/controller/autopilot/autopilot.lua);
--  this side provides:
--    - cross-VM helpers (run commands in the vehicle VM)
--    - navigation route pushing: detects when the game's navigation route changes
--      and pushes the path to the vehicle VM's autopilot controller
--    - metrics mirror for external tools
--
--  Path A does not touch the steering input at all, so nothing here is
--  required for the car to drive. Safe to leave installed.
-- ============================================================================

local M = {}

-- Global entry point for the input action (Options > Controls: "Autopilot: Toggle
-- Autodrive", default key U; see lua/ge/extensions/core/input/actions/autopilot.json
-- and settings/inputmaps/keyboard_autopilot.json). The modScript reliably runs at
-- startup, so this global exists before any key press. It self-heals the GE extension
-- if it was not auto-loaded at world init (HANDOVER 0.28), then toggles autodrive.
-- The engage/stop/no-route decision itself lives in the vehicle VM (autopilotCtl.toggleDrive).
_G.autopilotToggle = function()
  if not _G.autopilotNav then pcall(function() extensions.load('autopilotNav') end) end
  if _G.autopilotNav and _G.autopilotNav.toggleDrive then
    return _G.autopilotNav.toggleDrive()
  end
  return 'autopilot: navigation extension unavailable'
end


-- Called from the vehicle VM if we ever want push-based telemetry.
_G.autopilotVeReport = function(payload)
    _G.autopilotMirror = payload
end

-- GE -> VLUA helper: run a controller command on the player vehicle.
--   autopilotProbe.ve('autopilotCtl.wiggle(0.08,0.5,8)')
function M.ve(chunk)
    local ok, veh = pcall(function() return be:getPlayerVehicle(0) end)
    if not ok or not veh then return 'no player vehicle' end
    local ok2, err = pcall(function() veh:queueLuaCommand(chunk) end)
    return ok2 and 'queued' or ('failed: ' .. tostring(err))
end

-- Read the controller's metrics out of the vehicle VM (synchronous-ish echo).
function M.metrics()
    return M.ve('_G.autopilotGE = nil; local m = autopilotCtl and autopilotCtl.metrics(); ' ..
                'if m then obj:queueGameEngineLua("autopilotProbe.metricsCb(" .. dumps(m) .. ")") end')
end

function M.metricsCb(t)
    _G.autopilotMirror = t
    return t
end

-- ---------------------------------------------------------------------------
--  NAVIGATION ROUTE PUSHING
--
--  The game's navigation system (core_groundMarkers) stores the planned route
--  in routePlanner.path. When the user sets a destination via the in-game UI,
--  this route changes. We detect the change and push the path to the vehicle
--  VM's autopilot controller.
--
--  Poll interval: 1 second (route changes are infrequent).
-- ---------------------------------------------------------------------------

local lastRouteHash = nil
local routePollAcc = 0
local ROUTE_POLL_HZ = 1

local function serializeRoute(path)
    -- Build a Lua table literal string for the vehicle VM
    -- Format: {x=..., y=...}, {x=..., y=...}, ...
    -- Path points from core_groundMarkers.routePlanner.path have format:
    --   {distToTarget=number, pos=vec3(x,y,z), linkCount=number}
    local parts = {}
    for i = 1, #path do
        local p = path[i]
        local x, y, z
        if p.pos then
            -- Navigation graph node format
            x, y, z = p.pos.x, p.pos.y, p.pos.z
        elseif type(p) == 'table' or type(p) == 'cdata' then
            -- Direct vec3 format
            x, y, z = p.x, p.y, p.z
        else
            return nil  -- unexpected format
        end
        -- z kept so the vehicle tracker can disambiguate vertical self-crossings (ramps/bridges)
        parts[i] = string.format('{x=%.3f,y=%.3f,z=%.3f}', x, y, z or 0)
    end
    return '{' .. table.concat(parts, ',') .. '}'
end

local function routeHash(path)
    -- Quick hash: count + first/last point coords
    if not path or #path == 0 then return nil end
    local first, last = path[1], path[#path]
    local fx, fy, fz, lx, ly, lz
    if first.pos then fx, fy, fz = first.pos.x, first.pos.y, first.pos.z else fx, fy, fz = first.x, first.y, first.z end
    if last.pos  then lx, ly, lz = last.pos.x, last.pos.y, last.pos.z  else lx, ly, lz = last.x, last.y, last.z  end
    return string.format('%d:%.1f,%.1f,%.1f:%.1f,%.1f,%.1f',
        #path, fx, fy, fz or 0, lx, ly, lz or 0)
end

function M.pushRoute()
    -- Manually push the current route to the vehicle VM
    local rplan = core_groundMarkers and core_groundMarkers.routePlanner
    if not rplan or not rplan.path or #rplan.path < 2 then
        return 'no route available'
    end

    local serialized = serializeRoute(rplan.path)
    if not serialized then
        return 'route serialization failed'
    end

    local cmd = 'autopilotCtl.setRoute(' .. serialized .. ')'
    local result = M.ve(cmd)
    return result .. ' (' .. #rplan.path .. ' points, ' .. string.format('%.0f', rplan.distance or 0) .. ' m)'
end

function M.pushRouteAndNavigate()
    -- Push route AND engage navigation in one call
    local rplan = core_groundMarkers and core_groundMarkers.routePlanner
    if not rplan or not rplan.path or #rplan.path < 2 then
        return 'no route available'
    end

    local serialized = serializeRoute(rplan.path)
    if not serialized then
        return 'route serialization failed'
    end

    local cmd = 'autopilotCtl.setRoute(' .. serialized .. '); autopilotCtl.navigate(true)'
    local result = M.ve(cmd)
    return result .. ' (' .. #rplan.path .. ' points, ' .. string.format('%.0f', rplan.distance or 0) .. ' m)'
end

-- Auto-detect route changes (called from updateGFX or a timer)
function M.update(dt)
    if not dt then return end
    routePollAcc = routePollAcc + dt
    if routePollAcc < 1 / ROUTE_POLL_HZ then return end
    routePollAcc = 0

    local rplan = core_groundMarkers and core_groundMarkers.routePlanner
    if not rplan or not rplan.path or #rplan.path < 2 then
        if lastRouteHash then
            lastRouteHash = nil
            -- Route was removed; clear it in the vehicle VM
            M.ve('autopilotCtl.setRoute(nil)')
        end
        return
    end

    local h = routeHash(rplan.path)
    if h ~= lastRouteHash then
        lastRouteHash = h
        -- Route changed; push it
        local serialized = serializeRoute(rplan.path)
        if serialized then
            M.ve('autopilotCtl.setRoute(' .. serialized .. ')')
        end
    end
end

function M.shutdown()
    _G.autopilotVeReport = nil
    _G.autopilotMirror = nil
    _G.autopilotToggle = nil
end

return M
