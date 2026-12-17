-- ============================================================================
--  autopilot_probe / lua/ge/extensions/autopilotNav.lua   (GE / GELUA)
--
--  Real GE extension (the engine calls update(dt) on every loaded extension,
--  unlike a scripts/modScript.lua which is only a startup entry point).
--
--  Its job: watch the game's navigation route (core_groundMarkers.routePlanner
--  .path, the same path the in-game "set destination" UI fills) and push it to
--  the player vehicle's autopilot controller (vehicle VM) whenever it changes.
--
--  The route is computed asynchronously after the destination is set, so we
--  poll rather than hook setPath (which fires before the path exists).
--
--  Console (GE):
--      autopilotNav.push()                 -- push current route
--      autopilotNav.pushAndEngage()        -- push + engage navigation
--      autopilotNav.status()               -- last-seen route info
-- ============================================================================

local M = {}

local lastRouteHash = nil
local pollAcc = 0
local POLL_HZ = 2

-- Serialize the routePlanner path into a Lua table literal for the vehicle VM.
-- Path nodes have the form {distToTarget=number, pos=vec3(x,y,z), linkCount=number}.
local function serializeRoute(path)
    local parts = {}
    for i = 1, #path do
        local p = path[i]
        local x, y
        if p.pos then
            x, y = p.pos.x, p.pos.y
        elseif type(p) == 'table' or type(p) == 'cdata' then
            x, y = p.x, p.y
        else
            return nil
        end
        parts[i] = string.format('{x=%.3f,y=%.3f}', x, y)
    end
    return '{' .. table.concat(parts, ',') .. '}'
end

local function routeHash(path)
    if not path or #path == 0 then return nil end
    local first, last = path[1], path[#path]
    local fx, fy, lx, ly
    if first.pos then fx, fy = first.pos.x, first.pos.y else fx, fy = first.x, first.y end
    if last.pos  then lx, ly = last.pos.x, last.pos.y  else lx, ly = last.x, last.y  end
    return string.format('%d:%.1f,%.1f:%.1f,%.1f', #path, fx, fy, lx, ly)
end

-- Run a Lua chunk in the player vehicle's VM.
local function ve(chunk)
    local ok, veh = pcall(function() return be:getPlayerVehicle(0) end)
    if not ok or not veh then return 'no player vehicle' end
    local ok2, err = pcall(function() veh:queueLuaCommand(chunk) end)
    return ok2 and 'queued' or ('failed: ' .. tostring(err))
end

local function currentPath()
    local rplan = core_groundMarkers and core_groundMarkers.routePlanner
    if rplan and rplan.path and #rplan.path >= 2 then
        return rplan.path, rplan.distance
    end
    return nil, nil
end

function M.push()
    local path, dist = currentPath()
    if not path then return 'no route available' end
    local ser = serializeRoute(path)
    if not ser then return 'route serialization failed' end
    local r = ve('autopilotCtl.setRoute(' .. ser .. ')')
    return r .. ' (' .. #path .. ' points, ' .. string.format('%.0f', dist or 0) .. ' m)'
end

function M.pushAndEngage()
    local path, dist = currentPath()
    if not path then return 'no route available' end
    local ser = serializeRoute(path)
    if not ser then return 'route serialization failed' end
    local r = ve('autopilotCtl.setRoute(' .. ser .. '); autopilotCtl.navigate(true)')
    return r .. ' (' .. #path .. ' points, ' .. string.format('%.0f', dist or 0) .. ' m)'
end

-- Keybind entry point (M6): one press toggles autodrive. The vehicle VM owns nav.active,
-- so the engage/stop/no-route decision lives there; here we only keep the route mirror
-- fresh from the game's authoritative routePlanner and forward the press.
--   game route present -> push it (fresh) then toggle (engage, or stop if already driving)
--   no game route      -> clear the mirror then toggle (vehicle sees no route -> does nothing)
-- setRoute and toggleDrive are queued in one command so they run in order in the vehicle VM.
function M.toggleDrive()
    local path, dist = currentPath()
    if path and #path >= 2 then
        local ser = serializeRoute(path)
        if not ser then return 'route serialization failed' end
        return ve('autopilotCtl.setRoute(' .. ser .. '); autopilotCtl.toggleDrive()')
            .. ' (' .. #path .. ' pts, ' .. string.format('%.0f', dist or 0) .. ' m)'
    else
        return ve('autopilotCtl.setRoute(nil); autopilotCtl.toggleDrive()')
    end
end

function M.status()
    local path, dist = currentPath()
    return {
        routePoints = path and #path or 0,
        routeLen = dist,
        lastHash = lastRouteHash,
    }
end

-- One poll: if the route changed since last time, push it to the vehicle VM.
-- Returns a status string (also used by the on-demand requestRoute entry point).
function M.pollOnce()
    local path = currentPath()
    if not path then
        if lastRouteHash then
            lastRouteHash = nil
            ve('autopilotCtl.setRoute(nil)')
            return 'route cleared'
        end
        return 'no route'
    end

    local h = routeHash(path)
    if h ~= lastRouteHash then
        lastRouteHash = h
        local ser = serializeRoute(path)
        if ser then
            ve('autopilotCtl.setRoute(' .. ser .. ')')
            return 'route pushed (' .. #path .. ' pts)'
        end
        return 'serialize failed'
    end
    return 'unchanged'
end

-- On-demand entry point: called from the vehicle VM's update loop via
-- obj:queueGameEngineLua("autopilotNav.requestRoute()"). The GE extension's own
-- update() is not reliably dispatched for a mod loaded mid-session, so the
-- vehicle's proven 2 kHz controller loop drives the poll instead.
function M.requestRoute()
    return M.pollOnce()
end

-- Per-frame: detect route changes and push them (best-effort; the vehicle-driven
-- requestRoute() is the reliable path).
function M.update(dt)
    if type(dt) ~= 'number' then return end
    pollAcc = pollAcc + dt
    if pollAcc < 1 / POLL_HZ then return end
    pollAcc = 0
    M.pollOnce()
end

function M.shutdown() end

return M
