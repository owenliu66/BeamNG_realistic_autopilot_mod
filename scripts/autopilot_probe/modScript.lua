-- ============================================================================
--  autopilot_probe / scripts/autopilot_probe/modScript.lua   (GE / GELUA)
--
--  Thin game-engine side of the autopilot mod. The actuator lives in the
--  vehicle VM as a controller (lua/vehicle/controller/autopilot/autopilot.lua);
--  this side only provides the cross-VM helpers we will need for destination
--  selection and telemetry, and keeps a cached mirror of the controller's
--  metrics so the UI / external tools can read them without a round trip.
--
--  Path A does not touch the steering input at all, so nothing here is
--  required for the car to drive. Safe to leave installed.
-- ============================================================================

local M = {}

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

function M.shutdown()
    _G.autopilotVeReport = nil
    _G.autopilotMirror = nil
end

return M
