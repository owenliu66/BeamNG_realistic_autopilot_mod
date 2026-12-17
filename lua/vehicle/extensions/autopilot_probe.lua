-- ============================================================================
--  autopilot_probe / lua/vehicle/extensions/autopilot_probe.lua
--  Runs in the VEHICLE Lua VM (VLUA) of the player vehicle.
--
--  READ-ONLY. It walks tables and prints what exists; it never writes a value,
--  never calls an actuator, never changes a beam/hydro/powertrain device.
--
--  Output: autopilot_probe_report.txt in your BeamNG user folder, plus the same
--  text chunked to the console log.
--
--  Re-run from the vehicle Lua console:  autopilot_probe.run()
-- ============================================================================

local M = {}

local MAX_DEPTH  = 3
local MAX_KEYS   = 80      -- per table
local MAX_LINES  = 6000
local out, lineCount

-- ---------------------------------------------------------------------------
--  tiny serialiser
-- ---------------------------------------------------------------------------
local function sortedKeys(t)
    local keys = {}
    for k in pairs(t) do keys[#keys + 1] = k end
    table.sort(keys, function(a, b) return tostring(a) < tostring(b) end)
    return keys
end

local function isSteeringName(name)
    name = string.lower(tostring(name))
    return string.find(name, "steer") ~= nil
        or string.find(name, "rack") ~= nil
        or string.find(name, "torsion") ~= nil
        or string.find(name, "ffb") ~= nil
end

local function dump(value, depth, path, seen)
    if lineCount > MAX_LINES then return end
    if depth > MAX_DEPTH then
        out(string.rep("  ", depth) .. path .. " = <depth limit>")
        return
    end
    local tv = type(value)
    if tv == "table" then
        if seen[value] then
            out(string.rep("  ", depth) .. path .. " = <cycle>")
            return
        end
        seen[value] = true
        local keys = sortedKeys(value)
        out(string.rep("  ", depth) .. path .. " = table[" .. #keys .. " keys]")
        local shown = 0
        for _, k in ipairs(keys) do
            shown = shown + 1
            if shown > MAX_KEYS then
                out(string.rep("  ", depth) .. "  ... (truncated)")
                break
            end
            dump(value[k], depth + 1, tostring(k), seen)
        end
        seen[value] = nil
    elseif tv == "function" then
        out(string.rep("  ", depth) .. path .. " = function")
    elseif tv == "userdata" or tv == "thread" then
        out(string.rep("  ", depth) .. path .. " = " .. tv)
    else
        out(string.rep("  ", depth) .. path .. " = " .. tostring(value))
    end
end

-- List only the function names of a module (compact, tells us the real API).
local function listFunctions(mod, label)
    if type(mod) ~= "table" then
        out(string.format("%-16s : NOT PRESENT", label))
        return
    end
    local fns, vals = {}, {}
    for k, v in pairs(mod) do
        if type(v) == "function" then fns[#fns + 1] = tostring(k)
        else vals[#vals + 1] = string.format("%s(%s)", tostring(k), type(v)) end
    end
    table.sort(fns); table.sort(vals)
    out(string.format("%-16s : %d functions, %d fields", label, #fns, #vals))
    out("   fields : " .. table.concat(vals, ", "))
    out("   funcs  : " .. table.concat(fns, ", "))
end

-- ---------------------------------------------------------------------------
--  report writer
-- ---------------------------------------------------------------------------
local function writeReport(text)
    local bases = {}
    local function env(name)
        local ok, v = pcall(function() return os.getenv(name) end)
        return ok and v or nil
    end
    local la, appdata, up = env("LOCALAPPDATA"), env("APPDATA"), env("USERPROFILE")
    for _, b in ipairs({
        la and (la .. "\\BeamNG\\BeamNG.drive\\current\\"),
        appdata and (appdata .. "\\BeamNG\\BeamNG.drive\\"),
        up and (up .. "\\Documents\\BeamNG.drive\\"),
    }) do
        if b then bases[#bases + 1] = b .. "autopilot_probe_report.txt" end
    end

    for _, path in ipairs(bases) do
        local ok, f = pcall(io.open, path, "w")
        if ok and f then
            f:write(text)
            f:close()
            return path
        end
    end
    return nil
end

-- ---------------------------------------------------------------------------
--  the probe
-- ---------------------------------------------------------------------------
function M.run()
    local buf = {}
    lineCount = 0
    out = function(s) buf[#buf + 1] = s; lineCount = lineCount + 1 end

    out("=== autopilot_probe : steering interface report ===")
    for _, g in ipairs({"BEAMNG_GAME_VERSION", "BEAMNG_PRODUCT_NAME", "BEAMNG_USER_FOLDER"}) do
        out(string.format("%s = %s", g, tostring(_G[g])))
    end

    -- ---- vehicle identity --------------------------------------------------
    out("\n--- VEHICLE ---")
    out("v.name        = " .. tostring(rawget(_G, "v") and v.name))
    local ok, nm = pcall(function() return obj:getName() end)
    out("obj:getName() = " .. (ok and tostring(nm) or ("<unavailable: " .. tostring(nm) .. ">")))
    local ok2, id = pcall(function() return obj:getID() end)
    out("obj:getID()   = " .. (ok2 and tostring(id) or "<unavailable>"))

    -- ---- the modules we will live in --------------------------------------
    out("\n--- MODULE SURFACE (function names are the real API) ---")
    listFunctions(rawget(_G, "hydros"),     "hydros")
    listFunctions(rawget(_G, "input"),     "input")
    listFunctions(rawget(_G, "electrics"), "electrics")
    listFunctions(rawget(_G, "powertrain"),"powertrain")
    listFunctions(rawget(_G, "controller"),"controller")

    -- ---- hydros: FFB state + steering actuators ---------------------------
    out("\n--- HYDROS (scalars only; this is the FFB path) ---")
    local h = rawget(_G, "hydros")
    if type(h) == "table" then
        for _, k in ipairs(sortedKeys(h)) do
            if type(h[k]) ~= "table" and type(h[k]) ~= "function" then
                out(string.format("  %-28s = %s", tostring(k), tostring(h[k])))
            end
        end
        for _, key in ipairs({"hydros", "torsionHydros", "steeringHydros", "ffb", "ffbConfig", "settings"}) do
            if type(h[key]) == "table" then
                out("\n  hydros." .. key .. ":")
                dump(h[key], 2, key, {})
            end
        end
    end

    -- ---- input: how the physical wheel becomes a value --------------------
    out("\n--- INPUT ---")
    local inp = rawget(_G, "input")
    if type(inp) == "table" then
        for _, k in ipairs(sortedKeys(inp)) do
            if type(inp[k]) ~= "table" and type(inp[k]) ~= "function" then
                out(string.format("  %-28s = %s", tostring(k), tostring(inp[k])))
            end
        end
        if type(inp.state) == "table" then
            for _, k in ipairs(sortedKeys(inp.state)) do
                if isSteeringName(k) then
                    out("\n  input.state." .. tostring(k) .. ":")
                    dump(inp.state[k], 2, tostring(k), {})
                end
            end
        end
    end

    -- ---- electrics: steering-related signals ------------------------------
    out("\n--- ELECTRICS (steering-related values) ---")
    local el = rawget(_G, "electrics")
    if type(el) == "table" and type(el.values) == "table" then
        for _, k in ipairs(sortedKeys(el.values)) do
            if isSteeringName(k) then
                out(string.format("  %-28s = %s", tostring(k), tostring(el.values[k])))
            end
        end
    end

    -- ---- powertrain: is there a steering node / device? -------------------
    out("\n--- POWERTRAIN devices ---")
    local pt = rawget(_G, "powertrain")
    if type(pt) == "table" then
        local devList
        for _, fname in ipairs({"getDevicesByType", "getDevicesByCategory"}) do
            if type(pt[fname]) == "function" then
                for _, arg in ipairs({"steering", "steeringInput", "servo", "torqueProvider"}) do
                    local okd, res = pcall(function() return pt[fname](arg) end)
                    if okd and type(res) == "table" then
                        out(string.format("  %s(%q) -> %d devices", fname, arg, #res))
                        for _, d in ipairs(res) do
                            out(string.format("     name=%s type=%s mode=%s",
                                tostring(d.name), tostring(d.type), tostring(d.mode)))
                        end
                        devList = devList or res
                    end
                end
            end
        end
        if type(pt.devices) == "table" then
            out("  devices table keys containing 'steer':")
            for _, k in ipairs(sortedKeys(pt.devices)) do
                if isSteeringName(k) then out("     " .. tostring(k)) end
            end
        end
    end

    -- ---- jbeam data: sections, hydros, slots ------------------------------
    out("\n--- JBEAM DATA (v.data) ---")
    if type(rawget(_G, "v")) == "table" and type(v.data) == "table" then
        local secs = sortedKeys(v.data)
        out("  sections (" .. #secs .. "): " .. table.concat((function()
            local t = {} for i = 1, math.min(#secs, 200) do t[#t + 1] = tostring(secs[i]) end return t
        end)(), ", "))

        for _, sec in ipairs({"hydros", "torsionbars", "torqueedgers"}) do
            if type(v.data[sec]) == "table" then
                out("\n  v.data." .. sec .. ":")
                dump(v.data[sec], 2, sec, {})
            end
        end

        -- Slot names: this is how we find the license-plate slot family.
        out("\n  v.data.slots (slotType names):")
        if type(v.data.slots) == "table" then
            for _, row in ipairs(v.data.slots) do
                if type(row) == "table" then
                    out("     " .. tostring(row[1]) .. "  default=" .. tostring(row[2]))
                end
            end
        end

        -- Any steering-named key anywhere in the jbeam data, names only.
        out("\n  steering-named top-level jbeam keys:")
        for _, k in ipairs(secs) do
            if isSteeringName(k) then out("     " .. tostring(k)) end
        end
    else
        out("  v.data not reachable")
    end

    out("\n=== END OF REPORT ===")

    -- ---- emit --------------------------------------------------------------
    local text = table.concat(buf, "\n")
    local path = writeReport(text)
    print("[autopilot_probe] report written to: " .. tostring(path))
    print("[autopilot_probe] if nil, the text is below:")
    -- chunked print: the console truncates very long single prints
    local i = 1
    while i <= #text and i < 20000 do
        print(string.sub(text, i, i + 900))
        i = i + 901
    end

    -- ack the GE side so it stops re-injecting
    local okAck, errAck = pcall(function()
        obj:queueGameEngineLua("autopilotProbeAck and autopilotProbeAck(" .. tostring(obj:getID()) .. ")")
    end)
    if not okAck then
        print("[autopilot_probe] GE ack failed: " .. tostring(errAck))
    end
end

-- Run once, a few seconds after load, so the vehicle is fully initialised.
local elapsed, done = 0, false
function M.updateGFX(dt)
    if done then return end
    elapsed = elapsed + dt
    if elapsed > 3 then
        done = true
        local ok, err = pcall(M.run)
        if not ok then print("[autopilot_probe] run error: " .. tostring(err)) end
    end
end

function M.shutdown() end

return M
