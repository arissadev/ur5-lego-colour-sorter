--lua
local okS, s = pcall(require, 'sim'); if okS and s then sim = s end
if not simIK then local ok, m = pcall(require, 'simIK'); if ok then simIK = m end end
if not simUI then local ok, m = pcall(require, 'simUI'); if ok then simUI = m end end

---------------- parameters ----------------
local N_BRICKS   = 18          -- bricks to feed (6 of each colour, shuffled)
local BELT_V     = 0.18        -- conveyor speed  [m/s]
local GAP        = 0.11        -- min. spacing between bricks [m]
local PICK_X     = 0.0
local BELT_Y, BELT_Z = -0.50, 0.75
local SAFE_Z     = 0.95        -- travel height of the tool [m]
-- U-shaped conveyor path (arc-length parametrisation)
local X_IN, X_TURN, Y_OUT, Y_RET, R_TURN = 0.45, -1.35, -0.90, -0.50, 0.20
local L1 = X_IN - X_TURN                  -- outgoing straight  (-X direction)
local L2 = math.pi * R_TURN               -- 180 deg U-turn
local L3 = PICK_X - X_TURN                -- return straight    (+X direction)
local S_PICK = L1 + L2 + L3
local CAM_X = -0.35
local V_TOOL     = 0.60        -- Cartesian tool speed [m/s]
local BIN = { RED = {-0.30, 0.55}, GREEN = {0.00, 0.55}, BLUE = {0.30, 0.55} }
local BIN_FLOOR  = 0.71
local COLOURS = { RED = {0.85, 0.10, 0.10}, GREEN = {0.10, 0.70, 0.15}, BLUE = {0.10, 0.25, 0.90} }
local BW, BD, BH = 0.064, 0.032, 0.0192   -- 2x4 brick body (2x scale of real Lego)
local STUD_D, STUD_H = 0.0096, 0.0034
local BRICK_TOP = BELT_Z + BH + STUD_H

---------------- compat helpers ----------------
local function setPos(h, p, rel) rel = rel or -1
    if not pcall(sim.setObjectPosition, h, p, rel) then sim.setObjectPosition(h, rel, p) end end
local function setMat(h, m, rel) rel = rel or -1
    if not pcall(sim.setObjectMatrix, h, m, rel) then sim.setObjectMatrix(h, rel, m) end end
local function getPos(h) return sim.getObjectPosition(h, -1) end
local function removeObj(h) if not pcall(sim.removeObjects, {h}) then pcall(sim.removeObject, h) end end

---------------- state ----------------
local ur5, tip, target, vs, ikEnv, ikGroup
local bricks, feed, nextId = {}, {}, 1
local spawned, sorted = 0, {RED = 0, GREEN = 0, BLUE = 0}
local correct = 0
local seg, state, held, cycleStart = nil, 'homing', nil, 0
local log, ui, view = {}, nil, nil
local tStart = 0
local lastSpawn = nil

local function now() return sim.getSimulationTime() end

local function pathPose(sv)
    if sv < L1 then return X_IN - sv, Y_OUT, math.pi end
    if sv < L1 + L2 then
        local ph = -math.pi / 2 - (sv - L1) / R_TURN
        return X_TURN + R_TURN * math.cos(ph), (Y_OUT + Y_RET) / 2 + R_TURN * math.sin(ph),
               math.atan2(-math.cos(ph), math.sin(ph))
    end
    return X_TURN + (sv - L1 - L2), Y_RET, 0
end
local function brickMatrix(sv)
    local x, y, yaw = pathPose(sv)
    return sim.buildMatrix({x, y, BELT_Z + BH / 2}, {0, 0, yaw})
end

local lights = {}
local function stackLight(g, a, r)
    local function set(h, on, col)
        if h then sim.setShapeColor(h, nil, sim.colorcomponent_ambient_diffuse,
            on and col or {col[1] * 0.25, col[2] * 0.25, col[3] * 0.25}) end
    end
    set(lights.g, g, {0.1, 1.0, 0.2}); set(lights.a, a, {1.0, 0.65, 0.0}); set(lights.r, r, {1.0, 0.1, 0.1})
end

local function makeBrick(colName)
    local SPAWN_X, BELT_Y = 0, 0
    local col = COLOURS[colName]
    local parts = {}
    local body = sim.createPrimitiveShape(sim.primitiveshape_cuboid, {BW, BD, BH}, 0)
    setPos(body, {SPAWN_X, BELT_Y, BELT_Z + BH / 2})
    parts[#parts + 1] = body
    for _, dx in ipairs({-0.024, -0.008, 0.008, 0.024}) do
        for _, dy in ipairs({-0.008, 0.008}) do
            local st = sim.createPrimitiveShape(sim.primitiveshape_cylinder, {STUD_D, STUD_D, STUD_H}, 0)
            setPos(st, {SPAWN_X + dx, BELT_Y + dy, BELT_Z + BH + STUD_H / 2})
            parts[#parts + 1] = st
        end
    end
    for _, p in ipairs(parts) do sim.setShapeColor(p, nil, sim.colorcomponent_ambient_diffuse, col) end
    local h = sim.groupShapes(parts)
    sim.setShapeColor(h, nil, sim.colorcomponent_ambient_diffuse, col)
    sim.setObjectAlias(h, 'Brick' .. nextId)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    setMat(h, brickMatrix(0))
    local b = {h = h, id = nextId, s = 0, trueCol = colName, seen = nil, tSpawn = now()}
    nextId = nextId + 1
    return b
end

---------------- tool pose ----------------
local function toolMatrix(p)
    -- tool Z points down, yaw follows the base angle so the wrist does not wind up
    local th = math.atan2(p[2], p[1])
    local mz = sim.buildMatrix({0, 0, 0}, {0, 0, th})
    local mx = sim.buildMatrix({0, 0, 0}, {math.pi, 0, 0})
    local m = sim.multiplyMatrices(mz, mx)
    m[4], m[8], m[12] = p[1], p[2], p[3]
    return m
end

local function smooth(s) return s * s * (3 - 2 * s) end

-- mode 'lin': straight line; mode 'cyl': sweep around the base (angle, radius, z)
local function moveTo(p1, mode, onDone)
    local p0 = seg and seg.p1 or getPos(target)
    local d
    if mode == 'cyl' then
        local a0, a1 = math.atan2(p0[2], p0[1]), math.atan2(p1[2], p1[1])
        local r0 = math.sqrt(p0[1]^2 + p0[2]^2)
        local r1 = math.sqrt(p1[1]^2 + p1[2]^2)
        d = math.abs(a1 - a0) * (r0 + r1) / 2 + math.abs(r1 - r0) + math.abs(p1[3] - p0[3])
    else
        d = math.sqrt((p1[1]-p0[1])^2 + (p1[2]-p0[2])^2 + (p1[3]-p0[3])^2)
    end
    seg = {p0 = p0, p1 = p1, mode = mode, t = 0, T = math.max(0.25, 1.5 * d / V_TOOL), onDone = onDone}
end

local function segPoint(sg, s)
    local p0, p1 = sg.p0, sg.p1
    if sg.mode == 'cyl' then
        local a0, a1 = math.atan2(p0[2], p0[1]), math.atan2(p1[2], p1[1])
        local r0 = math.sqrt(p0[1]^2 + p0[2]^2)
        local r1 = math.sqrt(p1[1]^2 + p1[2]^2)
        local a = a0 + (a1 - a0) * s
        local r = r0 + (r1 - r0) * s
        return {r * math.cos(a), r * math.sin(a), p0[3] + (p1[3] - p0[3]) * s}
    end
    return {p0[1] + (p1[1]-p0[1]) * s, p0[2] + (p1[2]-p0[2]) * s, p0[3] + (p1[3]-p0[3]) * s}
end

local function solveIK()
    if simIK.handleGroup then
        simIK.handleGroup(ikEnv, ikGroup, {syncWorlds = true, allowError = true})
    else
        simIK.applyIkEnvironmentToScene(ikEnv, ikGroup)
    end
end

local function setStatus(txt)
    if ui then pcall(simUI.setLabelText, ui, 2, txt) end
end
local function refreshUI()
    if not ui then return end
    pcall(simUI.setLabelText, ui, 4, tostring(sorted.RED))
    pcall(simUI.setLabelText, ui, 6, tostring(sorted.GREEN))
    pcall(simUI.setLabelText, ui, 8, tostring(sorted.BLUE))
    local total = sorted.RED + sorted.GREEN + sorted.BLUE
    local t = now() - tStart
    local thr = (t > 0) and (total / t * 60) or 0
    pcall(simUI.setLabelText, ui, 10, string.format('%d / %d   (%.1f bricks/min)', total, N_BRICKS, thr))
    pcall(simUI.setLabelText, ui, 12, string.format('%.0f %%', total > 0 and 100 * correct / total or 100))
end

---------------- pick & place sequence ----------------
local PICK_ABOVE = {PICK_X, BELT_Y, SAFE_Z}

local function startCycle(b)
    state, held, cycleStart = 'picking', b, now()
    stackLight(true, false, false)
    b.reserved = true
    setStatus(string.format('Picking brick #%d (%s)', b.id, b.seen))
    moveTo({PICK_X, BELT_Y, BRICK_TOP + 0.001}, 'lin', function()
        sim.setObjectParent(b.h, tip, true)                 -- vacuum ON
        for i, bb in ipairs(bricks) do if bb == b then table.remove(bricks, i) break end end
        moveTo(PICK_ABOVE, 'lin', function()
            local bp = BIN[b.seen]
            setStatus(string.format('Placing brick #%d in %s bin', b.id, b.seen))
            moveTo({bp[1], bp[2], SAFE_Z}, 'cyl', function()
                moveTo({bp[1], bp[2], 0.83}, 'lin', function()
                    sim.setObjectParent(b.h, -1, true)      -- vacuum OFF, brick drops
                    local n = sorted[b.seen]
                    local layer = math.floor(n / 6)
                    local k = n % 6
                    local ox = ((k % 2) - 0.5) * 0.08
                    local oy = (math.floor(k / 2) - 1) * 0.05
                    setMat(b.h, sim.buildMatrix({bp[1] + ox, bp[2] + oy, BIN_FLOOR + BH / 2 + layer * (BH + STUD_H)}, {0, 0, 0}))
                    sorted[b.seen] = n + 1
                    if b.seen == b.trueCol then correct = correct + 1 end
                    local ct = now() - cycleStart
                    log[#log + 1] = string.format('%d,%s,%s,%.2f,%.2f', b.id, b.trueCol, b.seen, now(), ct)
                    print(string.format('[LegoSorter] brick #%d  true=%s  detected=%s  cycle=%.2fs', b.id, b.trueCol, b.seen, ct))
                    refreshUI()
                    moveTo({bp[1], bp[2], SAFE_Z}, 'lin', function()
                        moveTo(PICK_ABOVE, 'cyl', function()
                            state, held = 'idle', nil
                            stackLight(false, true, false)
                            setStatus('Waiting for next brick')
                        end)
                    end)
                end)
            end)
        end)
    end)
end

---------------- vision ----------------
local function classify()
    local ok, img = pcall(function()
        if sim.getVisionSensorImg then
            local buf = sim.getVisionSensorImg(vs)
            return sim.unpackUInt8Table(buf)
        else
            local buf = sim.getVisionSensorCharImage(vs)
            return sim.unpackUInt8Table(buf)
        end
    end)
    if not ok or not img then return nil end
    local cnt = {RED = 0, GREEN = 0, BLUE = 0}
    for py = 13, 20 do for px = 13, 20 do          -- central 8x8 ROI of the 32x32 image
        local i = (py - 1) * 96 + (px - 1) * 3 + 1
        local r, g, b = img[i], img[i + 1], img[i + 2]
        if r > 70 and r > 1.6 * g and r > 1.6 * b then cnt.RED = cnt.RED + 1
        elseif g > 60 and g > 1.3 * r and g > 1.3 * b then cnt.GREEN = cnt.GREEN + 1
        elseif b > 70 and b > 1.3 * r and b > 1.3 * g then cnt.BLUE = cnt.BLUE + 1 end
    end end
    local best, n = nil, 20           -- need at least 20 of 64 ROI pixels coloured
    for k, v in pairs(cnt) do if v > n then best, n = k, v end end
    return best, n
end

---------------- callbacks ----------------
function sysCall_init()
    ur5    = sim.getObject('/UR5')
    tip    = sim.getObject('/UR5_tip')
    target = sim.getObject('/UR5_target')
    vs     = sim.getObject('/ColourSensor')
    lights.g = sim.getObject('/StackGreen', {noError = true}); if lights.g == -1 then lights.g = nil end
    lights.a = sim.getObject('/StackAmber', {noError = true}); if lights.a == -1 then lights.a = nil end
    lights.r = sim.getObject('/StackRed',   {noError = true}); if lights.r == -1 then lights.r = nil end
    stackLight(false, true, false)

    ikEnv = simIK.createEnvironment()
    ikGroup = simIK.createGroup(ikEnv)
    simIK.setGroupCalculation(ikEnv, ikGroup, simIK.method_damped_least_squares, 0.02, 60)
    simIK.addElementFromScene(ikEnv, ikGroup, ur5, tip, target, simIK.constraint_pose)

    -- shuffled feed: 6 red, 6 green, 6 blue
    local cols = {'RED', 'GREEN', 'BLUE'}
    for i = 1, N_BRICKS do feed[i] = cols[(i - 1) % 3 + 1] end
    math.randomseed(42)
    for i = #feed, 2, -1 do local j = math.random(i); feed[i], feed[j] = feed[j], feed[i] end

    -- move from the model's start pose to the home pose above the pick point
    local m0 = sim.getObjectMatrix(tip, -1)
    local m1 = toolMatrix(PICK_ABOVE)
    seg = {interp = true, m0 = m0, m1 = m1, t = 0, T = 3.0, p1 = PICK_ABOVE,
           onDone = function() state = 'idle' setStatus('Waiting for next brick') end}

    if simUI then
        local xml = [[<ui title="UR5 Lego Colour Sorter" closeable="false" resizable="false" placement="relative" position="20,20" layout="form">
            <label text="Status:"/><label id="2" text="Homing robot"/>
            <label text="Red bin:"/><label id="4" text="0"/>
            <label text="Green bin:"/><label id="6" text="0"/>
            <label text="Blue bin:"/><label id="8" text="0"/>
            <label text="Sorted:"/><label id="10" text="0"/>
            <label text="Accuracy:"/><label id="12" text="-"/>
        </ui>]]
        local ok, u = pcall(simUI.create, xml)
        if ok then ui = u end
    end
    pcall(function()
        view = sim.floatingViewAdd(0.84, 0.82, 0.3, 0.33, 0)
        sim.adjustView(view, vs, 64)
    end)
    tStart = 0
    print('[LegoSorter] started: ' .. N_BRICKS .. ' bricks to sort')
end

function sysCall_actuation()
    local dt = sim.getSimulationTimeStep()

    -- 1) feed new bricks
    if spawned < N_BRICKS then
        local last = bricks[#bricks]
        if (not last or last.s > GAP + 0.02) and (not lastSpawn or now() - lastSpawn > 1.2) then
            spawned = spawned + 1
            local b = makeBrick(feed[spawned])
            bricks[#bricks + 1] = b
            lastSpawn = now()
        end
    end

    -- 2) conveyor: bricks advance until the pick point / the brick in front
    for i, b in ipairs(bricks) do
        if not b.reserved then
            local limit = S_PICK
            if i > 1 then limit = math.min(limit, bricks[i - 1].s - GAP) end
            local ns = math.min(b.s + BELT_V * dt, limit)
            if ns > b.s then
                b.s = ns
                setMat(b.h, brickMatrix(b.s))
            end
        end
    end

    -- 3) robot state machine
    if state == 'idle' then
        local b = bricks[1]
        if b and b.s >= S_PICK - 1e-4 and b.seen then startCycle(b) end
        if spawned >= N_BRICKS and #bricks == 0 and state == 'idle' then
            state = 'done'
            setStatus('Finished - all bricks sorted')
            stackLight(true, false, false)
            local t = now() - tStart
            print(string.format('[LegoSorter] DONE: %d bricks in %.1f s  (%.1f bricks/min)  R=%d G=%d B=%d  accuracy=%d/%d',
                N_BRICKS, t, N_BRICKS / t * 60, sorted.RED, sorted.GREEN, sorted.BLUE, correct, N_BRICKS))
            local logPath = sim.getStringParam(sim.stringparam_scene_path) .. '/lego_sort_log.csv'
            local okf, f = pcall(io.open, logPath, 'w')
            if okf and f then
                f:write('brick_id,true_colour,detected_colour,t_place_s,cycle_time_s\n')
                for _, l in ipairs(log) do f:write(l .. '\n') end
                f:close()
                print('[LegoSorter] log written to ' .. logPath)
            end
        end
    end

    -- 4) trajectory interpolation + IK
    if seg then
        seg.t = seg.t + dt
        local s = smooth(math.min(1, seg.t / seg.T))
        if seg.interp then
            setMat(target, sim.interpolateMatrices(seg.m0, seg.m1, s))
        else
            setMat(target, toolMatrix(segPoint(seg, s)))
        end
        solveIK()
        if seg.t >= seg.T then
            local cb = seg.onDone
            local p1 = seg.p1
            seg = nil
            if cb then cb() end
        end
    end
end

function sysCall_sensing()
    sim.handleVisionSensor(vs)
    local col = classify()
    if col then
        -- give the colour to the un-classified brick closest to the camera
        local best, bd = nil, 0.015
        for _, b in ipairs(bricks) do
            if b.s > L1 + L2 then
                local d = math.abs((X_TURN + b.s - L1 - L2) - CAM_X)
                if not b.seen and d < bd then best, bd = b, d end
            end
        end
        if best then
            best.seen = col
            print(string.format('[LegoSorter] vision: brick #%d detected as %s', best.id, col))
        end
    end
end

function sysCall_cleanup()
    for i = 1, nextId - 1 do
        local h = sim.getObject('/Brick' .. i, {noError = true})
        if h and h ~= -1 then removeObj(h) end
    end
    if ui then pcall(simUI.destroy, ui) end
    if view then pcall(sim.floatingViewRemove, view) end
    if ikEnv then pcall(simIK.eraseEnvironment, ikEnv) end
end
