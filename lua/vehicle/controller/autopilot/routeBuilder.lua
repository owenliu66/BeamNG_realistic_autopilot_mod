-- ============================================================================
--  autopilot_probe / lua/vehicle/controller/autopilot/routeBuilder.lua  (VEHICLE VM)
--
--  Faithful Lua port of ref/generate_route.py. It bakes the game's coarse
--  navigation route (core_groundMarkers.routePlanner.path = the road CENTERLINE,
--  pushed to the controller as nav.route) into a DETAILED route: every waypoint
--  offset sideways into the correct driving lane, with sharp corners chamfered.
--
--  It reads the SAME nav graph the offline CSVs were exported from -- the live
--  mapmgr.mapData (graph / positions / radius / rules) -- instead of the CSVs, so
--  it runs once at engage with no file I/O. Data model: ref/export_README.md.
--
--  Why bake once: the per-frame lane model (computeLaneScalar + virtual corners)
--  churned as routePlanner re-rooted the path at the car every ~1 s. Baking the
--  lane path ONCE per destination change and pure-pursuing it is stable and
--  deterministic. See autopilot.lua setRoute / navStep.
--
--  Public:
--    routeBuilder.build(route, opts) -> detailed (array of {x,y,z}) , or nil,err
--      route : 1-based array of {x,y,z} world points (coarse centreline, in order)
--      opts  : { matchMax=0.05, minTurnAngleDeg=50, minTurnRadius=5,
--                rightHandDrive=<bool or nil->read mapmgr.rules> }
--      The true START point (route[1], the car / routePlanner origin) is PREPENDED and the
--      true final DESTINATION point (route[#route]) is APPENDED to the output, so the baked
--      route spans the car exactly start-to-goal even though node matching drops both
--      interpolated ends (they sit a few-to-27 m off the graph). See the prepend/append
--      blocks in build() for why the START prepend is required for the look-ahead selector.
--    routeBuilder.exportRoute(route, outpath, opts) -> {path,points,matched,dropped}
--      Writes the route + node-matching diagnostics CSV (see the function comment).
--    routeBuilder.stats() -> last bake/match diagnostics
--
--  Console (vehicle Lua):
--    local rb = loadfile('mods/unpacked/autopilot_probe/lua/vehicle/controller/autopilot/routeBuilder.lua')()
--    rb.build(nav.route)
-- ============================================================================

local M = {}

-- node-type enum (mirrors generate_route.py node_type)
local ROAD, LANE_ADJ, JUNCTION, END = 0, 1, 2, 3

-- per-bake node-type cache (node types are static for a loaded map, but we clear
-- it each bake so a level change can never serve stale classifications).
local typeCache = {}
local lastStats = {}

-- ---------------------------------------------------------------------------
--  small helpers
-- ---------------------------------------------------------------------------
local function countCh(s, ch)
    local n = 0
    for i = 1, #s do if s:sub(i, i) == ch then n = n + 1 end end
    return n
end

-- Flip a lanes string to OUR travel direction: REVERSE the order AND swap +/-.
-- lanes is stored in the edge's canonical inNode->outNode frame (index 0 = leftmost,
-- '+' = legal inNode->outNode). When we traverse outNode->inNode, reversing the order
-- re-indexes so index 0 = leftmost of OUR travel, but the '+'/'-' markers are FIXED
-- physical lane properties (which way that lane flows) -- so we must ALSO swap them so
-- '+' again means "legal for OUR travel". Reversing WITHOUT swapping (a plain [::-1])
-- leaves '+' pointing at the ONCOMING lanes on against-canonical edges -> the lane
-- offset lands on the wrong side of the road (the DR668 / South Belasco wrong-side bug).
local function flipLanes(s)
    local o = {}
    for i = #s, 1, -1 do
        local c = s:sub(i, i)
        o[#o + 1] = (c == '+') and '-' or (c == '-' and '+' or c)
    end
    return table.concat(o)
end

-- end - start, wrapped to [-pi, pi]  (Lua % is floor-mod, matches python %)
local function headingDiff(start, endv)
    local d = endv - start
    d = (d + math.pi) % (2 * math.pi) - math.pi
    return d
end

-- round-half-up (python round() is banker's; for these small integer lane
-- choices the two agree except on exact .5 ties, which do not occur here).
local function round(x) return math.floor(x + 0.5) end

-- ---------------------------------------------------------------------------
--  graph access (live mapmgr.mapData)
-- ---------------------------------------------------------------------------
local function graph() return mapmgr.mapData.graph end
local function positions() return mapmgr.mapData.positions end
local function radiusOf(id) return mapmgr.mapData.radius[id] end

local function edge(a, b)
    local g = graph()
    return (g[a] and g[a][b]) or (g[b] and g[b][a])
end

local function coords(id)
    local p = positions()[id]
    if not p then return nil end
    return p.x, p.y, p.z
end

-- a two-way edge has both a '+' and a '-' lane, which always appear as an
-- adjacent "+-" or "-+" pair (mirrors python: '-+' in lanes or '+-' in lanes).
local function bidir(lanes)
    return (lanes:find('-+', 1, true) ~= nil) or (lanes:find('+-', 1, true) ~= nil)
end

-- incident edges of a node, each once (adjacency lists each physical edge once
-- per endpoint). Returns in, out, bi edge tables (canonical inNode/outNode frame).
local function connections(nodeId)
    local adj = graph()[nodeId]
    local inE, outE, biE = {}, {}, {}
    if not adj then return inE, outE, biE end
    for _, e in pairs(adj) do
        local lanes = e.lanes or ''
        local bi = bidir(lanes)
        if e.inNode == nodeId then
            if bi then biE[#biE + 1] = e else outE[#outE + 1] = e end
        elseif e.outNode == nodeId then
            if bi then biE[#biE + 1] = e else inE[#inE + 1] = e end
        end
    end
    return inE, outE, biE
end

local function nodeType(nodeId)
    local t = typeCache[nodeId]
    if t ~= nil then return t end
    local inE, outE, biE = connections(nodeId)
    local nin, nout, nbi = #inE, #outE, #biE
    local inLanes, outLanes = 0, 0
    for _, e in ipairs(inE) do inLanes = inLanes + countCh(e.lanes or '', '+') end
    for _, e in ipairs(outE) do outLanes = outLanes + countCh(e.lanes or '', '+') end
    for _, e in ipairs(biE) do
        if e.inNode == nodeId then
            inLanes = inLanes + countCh(e.lanes or '', '-')
            outLanes = outLanes + countCh(e.lanes or '', '+')
        else
            inLanes = inLanes + countCh(e.lanes or '', '+')
            outLanes = outLanes + countCh(e.lanes or '', '-')
        end
    end
    if nin == 1 and nout == 1 and nbi == 0 then
        t = (inLanes == outLanes) and ROAD or LANE_ADJ
    elseif nin == 0 and nout == 0 and nbi == 2 then
        t = (biE[1].lanes == biE[2].lanes) and ROAD or LANE_ADJ
    elseif nin + nout + nbi == 1 then
        t = END
    else
        t = JUNCTION
    end
    typeCache[nodeId] = t
    return t
end

-- ---------------------------------------------------------------------------
--  match coarse route world points to graph nodes (nearest, grid-accelerated).
--  Keeps only points whose nearest node is within matchMax (real nodes ~0; the
--  interpolated start/destination points are a few m off and get dropped, exactly
--  like generate_route.py's `matchDist <= 0.01` filter). Records a per-point
--  diagnostic (nearest node id, distance, kept) in lastStats.matchDiag so the
--  matching can be exported/inspected (see M.exportRoute) -- this is how the
--  "dropping initial points" question is investigated.
-- ---------------------------------------------------------------------------
local function matchRoute(route, matchMax)
    local pos = positions()
    local CELL = 50
    local grid = {}
    local nNodes = 0
    for id, p in pairs(pos) do
        local key = math.floor(p.x / CELL) .. ',' .. math.floor(p.y / CELL)
        local c = grid[key]
        if not c then c = {}; grid[key] = c end
        c[#c + 1] = id
        nNodes = nNodes + 1
    end
    local maxD2 = matchMax * matchMax
    local coarse = {}
    local diag = {}
    local dropped = 0
    for i = 1, #route do
        local px, py = route[i].x, route[i].y
        local gx, gy = math.floor(px / CELL), math.floor(py / CELL)
        local best, bestD2 = nil, math.huge
        for dx = -1, 1 do
            for dy = -1, 1 do
                local c = grid[(gx + dx) .. ',' .. (gy + dy)]
                if c then
                    for _, id in ipairs(c) do
                        local p = pos[id]
                        local ddx, ddy = p.x - px, p.y - py
                        local d2 = ddx * ddx + ddy * ddy
                        if d2 < bestD2 then bestD2 = d2; best = id end
                    end
                end
            end
        end
        local kept = (best ~= nil) and (bestD2 <= maxD2)
        diag[i] = { nearest = best or '?', dist = best and math.sqrt(bestD2) or -1, kept = kept }
        if kept then
            coarse[#coarse + 1] = { x = route[i].x, y = route[i].y, z = route[i].z or 0, nodeId = best }
        else
            dropped = dropped + 1
        end
    end
    lastStats.matched = #coarse
    lastStats.dropped = dropped
    lastStats.nodes = nNodes
    lastStats.matchDiag = diag          -- per input point: {nearest, dist, kept}
    lastStats.coarseMatched = coarse    -- debug: {x,y,z,nodeId} in route order
    return coarse
end

-- ---------------------------------------------------------------------------
--  chamfer sharp corners (mirrors generate_route.py chamfer(), repeated passes).
--  det is a 1-based array of {x,y,z}.
-- ---------------------------------------------------------------------------
local function chamferOnce(det, minAngle, minRadius)
    local function norm(a, b)
        local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)
    end
    local count = 0
    local i = 2
    while i <= #det - 1 do
        local inh = math.atan2(det[i].y - det[i - 1].y, det[i].x - det[i - 1].x)
        local outh = math.atan2(det[i + 1].y - det[i].y, det[i + 1].x - det[i].x)
        if math.abs(headingDiff(inh, outh)) > minAngle then
            count = count + 1
            local cs = math.min(norm(det[i + 1], det[i]), norm(det[i - 1], det[i])) / 2
            if cs > minRadius then cs = minRadius end
            local p = det[i]
            local ax = p.x - cs * math.cos(inh); local ay = p.y - cs * math.sin(inh)
            local bx = p.x + cs * math.cos(outh); local by = p.y + cs * math.sin(outh)
            det[i]     = { x = ax, y = ay, z = p.z }
            table.insert(det, i + 1, { x = bx, y = by, z = p.z })
            i = i + 1
        end
        i = i + 1
    end
    return count
end

-- ---------------------------------------------------------------------------
--  main bake (0-based coarse view mirrors the python index arithmetic exactly)
-- ---------------------------------------------------------------------------
function M.build(route, opts)
    opts = opts or {}
    if not mapmgr or not mapmgr.mapData or not mapmgr.mapData.graph then
        return nil, 'mapmgr.mapData not loaded'
    end
    if type(route) ~= 'table' or #route < 3 then return nil, 'route too short' end

    local matchMax       = opts.matchMax or 0.05
    local minTurnAngle   = (opts.minTurnAngleDeg or 50) * math.pi / 180
    local minTurnRadius  = opts.minTurnRadius or 5.0
    local RHD            = opts.rightHandDrive
    if RHD == nil then RHD = (mapmgr.rules and mapmgr.rules.rightHandDrive) and true or false end

    local arr = matchRoute(route, matchMax)
    local nc = #arr
    if nc < 3 then return nil, 'fewer than 3 matched nodes' end

    -- 0-based view of the matched coarse route (python parity)
    local c = {}
    for i = 1, nc do c[i - 1] = arr[i] end

    typeCache = {}
    local detailed = {}          -- 1-based output
    local lane_choice = 0        -- 0 = legal lane farthest from curb; +1 toward curb
    local idx_done, idx_next = 1, 1
    local working_route_len = nc - 1
    local junctions, laneAdjs, ends = 0, 0, 0

    while idx_done < working_route_len do
        -- advance to the next special (non-ROAD) node
        while nodeType(c[idx_next].nodeId) == ROAD do
            if idx_next < working_route_len - 1 then idx_next = idx_next + 1 else break end
        end

        local specialId = c[idx_next].nodeId
        local prevNode  = c[idx_next - 1].nodeId
        local stype     = nodeType(specialId)
        local prev_edge = edge(prevNode, specialId)
        if not prev_edge then return nil, 'no edge ' .. tostring(prevNode) .. '->' .. tostring(specialId) end

        local num_legal_lanes = (prev_edge.inNode == prevNode)
            and countCh(prev_edge.lanes or '', '+')
            or  countCh(prev_edge.lanes or '', '-')

        local car_heading = math.atan2(c[idx_next].y - c[idx_next - 1].y,
                                       c[idx_next].x - c[idx_next - 1].x)
        local target_heading = math.atan2(c[idx_next + 1].y - c[idx_next].y,
                                          c[idx_next + 1].x - c[idx_next].x)

        if stype == JUNCTION then
            junctions = junctions + 1
            local exits = {}
            local jx, jy = coords(specialId)
            local _, special_out, special_bi = connections(specialId)
            for _, e in ipairs(special_out) do
                local ex, ey = coords(e.outNode)
                if ex then exits[#exits + 1] = { math.atan2(ey - jy, ex - jx), e } end
            end
            for _, e in ipairs(special_bi) do
                local far = (e.inNode == specialId) and e.outNode or e.inNode
                if far ~= prevNode then
                    local ex, ey = coords(far)
                    if ex then exits[#exits + 1] = { math.atan2(ey - jy, ex - jx), e } end
                end
            end
            table.sort(exits, function(a, b)
                return headingDiff(a[1], target_heading) < headingDiff(b[1], target_heading)
            end)
            local idx_target = 0
            for i = 1, #exits do
                if math.abs(target_heading - exits[i][1]) < 0.01 then idx_target = i - 1 break end
            end
            if #exits == 0 then
                lane_choice = 0
            elseif idx_target == 0 then                       -- turn left
                lane_choice = RHD and (num_legal_lanes - 1) or 0
            elseif idx_target == #exits - 1 then              -- turn right
                lane_choice = RHD and 0 or (num_legal_lanes - 1)
            else                                             -- straight-ish / middle exit
                if RHD then
                    lane_choice = num_legal_lanes - round((idx_target + 1) / #exits * num_legal_lanes)
                else
                    lane_choice = round((idx_target + 1) / #exits * num_legal_lanes) - 1
                end
            end
        elseif stype == LANE_ADJ then
            laneAdjs = laneAdjs + 1
            -- graph gives no lane-alignment info; the next JUNCTION decides the lane.
        elseif stype == END then
            ends = ends + 1
            lane_choice = num_legal_lanes - 1                 -- dead end: hug curb for the U-turn
        elseif stype == ROAD then
            lane_choice = num_legal_lanes - 1                 -- end of route: hug curb
        end

        -- assign the lane offset to every node in the decision window [idx_done .. idx_next]
        for i = idx_done, idx_next do
            local fx, fy, fz = c[i].x, c[i].y, c[i].z
            local in_edge = edge(c[i].nodeId, c[i - 1].nodeId)
            if not in_edge then return nil, 'no in-edge at ' .. tostring(c[i].nodeId) end

            -- geometric-RIGHT unit normal of the travel tangent (prev -> next)
            local tx = c[i + 1].x - c[i - 1].x
            local ty = c[i + 1].y - c[i - 1].y
            local nl = math.sqrt(tx * tx + ty * ty)
            local nx, ny
            if nl > 1e-9 then nx, ny = ty / nl, -tx / nl else nx, ny = 0, 0 end

            local lane_count = #(in_edge.lanes or '')
            if lane_count < 1 then lane_count = 1 end

            -- road half-width at this node (prefer the edge end that IS this node)
            local rw
            if in_edge.outNode == c[i].nodeId then rw = in_edge.outRadius
            elseif in_edge.inRadius then rw = in_edge.inRadius
            else rw = radiusOf(c[i].nodeId) end
            if not rw then rw = 4.0 end
            local lane_width = (rw * 2) / lane_count

            -- orient the lanes string to OUR travel (prev -> current); flip (reverse +
            -- swap) when we traverse outNode -> inNode so '+' marks the lanes legal for
            -- US. Then the '+' string positions are our lanes and their index gives the
            -- true lane-center position across the road.
            local oriented = (in_edge.inNode == c[i - 1].nodeId)
                and (in_edge.lanes or '')
                or  flipLanes(in_edge.lanes or '')

            -- 0-based string positions of the legal ('+') lanes
            local legal = {}
            for k = 1, lane_count do
                if oriented:sub(k, k) == '+' then legal[#legal + 1] = k - 1 end
            end
            if #legal == 0 then
                legal = {}
                for k = 1, lane_count do legal[#legal + 1] = k - 1 end
            end

            -- lane_choice counts from the FAR curb inward; which side is the curb
            -- flips with the drive side.
            local m = math.min(lane_choice, #legal - 1)
            local g
            if RHD then g = legal[#legal - m] else g = legal[m + 1] end

            local lane_offset = lane_width * (g - (lane_count - 1) / 2.0)
            fx = fx + nx * lane_offset
            fy = fy + ny * lane_offset
            detailed[#detailed + 1] = { x = fx, y = fy, z = fz }
        end

        idx_next = idx_next + 1
        idx_done = idx_next
    end

    -- chamfer sharp corners (repeat until stable, max 10 passes)
    local c1 = chamferOnce(detailed, minTurnAngle, minTurnRadius)
    local passes = 0
    while c1 > 0 and passes < 10 do
        c1 = chamferOnce(detailed, minTurnAngle, minTurnRadius)
        passes = passes + 1
    end

    -- Prepend the TRUE start point (the first raw route point = the car / routePlanner
    -- origin). matchRoute drops it (interpolated, off-graph: its nearest node is a few-to-27 m
    -- away), which makes the baked route start ~27 m AHEAD of the car. That is not cosmetic:
    -- navStep measures the look-ahead from the NEAREST ROUTE point (progress), not from the
    -- car. With the car behind route[1], progress pins near 0 and the look-ahead (progress+la)
    -- lands well down the route, so the car steers toward waypoint 2 while still behind
    -- waypoint 1 and cuts the first leg (the "selector picks the 2nd point" symptom). Prepending
    -- the exact car position makes route[1] = the car, so progress = 0 = car and the first leg
    -- genuinely runs car -> first lane node. Symmetric to the destination append below. It is
    -- NOT chamfered or lane-offset: it is the exact start, not a road vertex. (Mirrors
    -- generate_route.py prepending raw_route[0].)
    local start = route[1]
    if start and start.x then
        local first = detailed[1]
        local dup = first and ((first.x - start.x) ^ 2 + (first.y - start.y) ^ 2
                               + ((first.z or 0) - (start.z or 0)) ^ 2 < 0.01)
        lastStats.prependedStart = not dup
        if not dup then
            table.insert(detailed, 1, { x = start.x, y = start.y, z = start.z or 0 })
        end
    else
        lastStats.prependedStart = false
    end

    -- Append the TRUE final destination point (the last raw route point). matchRoute
    -- drops it when it is not on a graph node (the destination is usually an
    -- interpolated point a few m past the last matched node), which would otherwise
    -- make the baked route stop short of the destination. Appending guarantees the
    -- route ends AT the destination and that arrival detection targets it. It is NOT
    -- chamfered or lane-offset: it is the exact goal, not a road vertex. (Mirrors
    -- generate_route.py appending raw_destination.)
    local dest = route[#route]
    if dest and dest.x then
        local last = detailed[#detailed]
        local dup = last and ((last.x - dest.x) ^ 2 + (last.y - dest.y) ^ 2
                              + ((last.z or 0) - (dest.z or 0)) ^ 2 < 0.01)
        lastStats.appendedDestination = not dup
        if not dup then
            detailed[#detailed + 1] = { x = dest.x, y = dest.y, z = dest.z or 0 }
        end
    else
        lastStats.appendedDestination = false
    end

    lastStats.coarse = nc
    lastStats.detailed = #detailed
    lastStats.junctions = junctions
    lastStats.laneAdjs = laneAdjs
    lastStats.ends = ends
    lastStats.chamferPasses = passes
    lastStats.rightHandDrive = RHD
    return detailed, nil
end

-- Export the CURRENT route + node-matching diagnostics to a CSV so the matching can
-- be inspected offline (e.g. why initial points get dropped). One row per RAW route
-- point: seq,x,y,z,nearestNode,matchDist,kept,linkToPrevKept. `linkToPrevKept` is
-- LINK when this kept point's node is directly connected to the previous kept node
-- (path continuity), NOEDGE when it is not (a graph gap / authoring bug), FIRST for
-- the first kept point. Mirrors generate_route.py export_route_csv.
function M.exportRoute(route, outpath, opts)
    opts = opts or {}
    local matchMax = opts.matchMax or 0.05
    if not (mapmgr and mapmgr.mapData and mapmgr.mapData.graph) then
        return nil, 'mapmgr.mapData not loaded'
    end
    if type(route) ~= 'table' or #route < 1 then return nil, 'no route' end
    matchRoute(route, matchMax)   -- fills lastStats.matchDiag
    local diag = lastStats.matchDiag
    local g = graph()
    local f = io.open(outpath, 'w')
    if not f then return nil, 'cannot write ' .. outpath end
    f:write('seq,x,y,z,nearestNode,matchDist,kept,linkToPrevKept\n')
    local prevKept = nil
    for i = 1, #route do
        local d = diag[i]
        local link = ''
        if d.kept then
            if prevKept then
                link = (g[prevKept] and g[prevKept][d.nearest]) and 'LINK' or 'NOEDGE'
            else
                link = 'FIRST'
            end
            prevKept = d.nearest
        end
        f:write(string.format('%d,%.3f,%.3f,%.3f,%s,%.3f,%s,%s\n',
            i, route[i].x, route[i].y, route[i].z or 0,
            tostring(d.nearest), d.dist, d.kept and '1' or '0', link))
    end
    f:close()
    return { path = outpath, points = #route, matched = lastStats.matched, dropped = lastStats.dropped }
end

function M.stats() return lastStats end

return M
