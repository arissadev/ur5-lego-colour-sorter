--lua
-- Camera views for the UR5 LEGO colour sorter (CoppeliaSim)
-- Opens top, side and gripper views while the simulation runs.
-- Hidden parts are restored and the views are closed when it stops.

local okS, s = pcall(require, 'sim'); if okS and s then sim = s end

---------------- settings ----------------
-- eye, look: metres in the scene. up: which way is up in the picture.
-- width: metres shown across the view (smaller = zoomed in).
-- place: centre x, centre y, width, height, as fractions of the window (0,0 = bottom left).
local VIEWS = {
    {name = 'Top',     eye = {-0.52, -0.10, 4.0}, look = {-0.52, -0.10, 0.0}, up = {0, 1, 0}, width = 2.9, place = {0.84, 0.49, 0.30, 0.31}},
    {name = 'Side',    eye = {2.0, 0.05, 1.08},  look = {0.0, 0.05, 1.08},  up = {0, 0, 1}, width = 1.8, place = {0.52, 0.17, 0.30, 0.29}},
    -- the gripper camera rides on the tool: its numbers are relative to the suction tip,
    -- where x points away from the robot base and z points down
    {name = 'Gripper', eye = {0.16, 0.0, -0.13},  look = {0.0, 0.0, 0.02},    up = {0, 0, -1}, onTool = true, place = {0.84, 0.17, 0.30, 0.29}},
}

-- parts hidden while the simulation runs because they stand between a camera and the robot
-- (they come back when it stops; the scene's real light sources are not touched)
local HIDE = {CeilingLight = true, LightHanger = true}
-- the same, but only the ones on the side camera's side of the cell (x above SIDE_X, in metres)
local SIDE_X = 0.9
local HIDE_SIDE = {FencePost = true, FenceMesh = true, FenceRail = true, ControlCabinet = true, CabinetPlinth = true,
                   CabinetDoorGap = true, CabinetHandle = true, CabinetVent = true,
                   FireExtinguisher = true, ExtinguisherValve = true}

---------------- helpers ----------------
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function cross(a, b)
    return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]}
end
local function unit(a)
    local n = math.sqrt(a[1]^2 + a[2]^2 + a[3]^2)
    return {a[1] / n, a[2] / n, a[3] / n}
end
-- CoppeliaSim cameras look along their own +z axis, with +y up
local function lookAt(eye, look, up)
    local z = unit(sub(look, eye))
    local x = unit(cross(up, z))
    local y = cross(z, x)
    return {x[1], y[1], z[1], eye[1],
            x[2], y[2], z[2], eye[2],
            x[3], y[3], z[3], eye[3]}
end
local function setMat(h, m)
    if not pcall(sim.setObjectMatrix, h, m, -1) then sim.setObjectMatrix(h, -1, m) end
end

---------------- views ----------------
local cams, floats, hidden = {}, {}, {}

local function openView(v, source, tip)
    local cam = sim.copyPasteObjects({source}, 0)[1]
    cams[#cams + 1] = cam
    pcall(sim.setObjectAlias, cam, v.name .. 'ViewCam')
    pcall(sim.setObjectInt32Param, cam, sim.objintparam_visibility_layer, 0)   -- hide the camera icon

    local m = lookAt(v.eye, v.look, v.up)
    if v.onTool then
        setMat(cam, sim.multiplyMatrices(sim.getObjectMatrix(tip, -1), m))
        sim.setObjectParent(cam, tip, true)
    else
        setMat(cam, m)
        sim.setObjectFloatParam(cam, sim.camerafloatparam_ortho_size, v.width)
    end

    local p = v.place
    local view = sim.floatingViewAdd(p[1], p[2], p[3], p[4], 0)
    floats[#floats + 1] = view
    -- 64: close at simulation end, 128: never save into the scene, 16: flat view without perspective
    sim.adjustView(view, cam, 64 + 128 + (v.onTool and 0 or 16), v.name)
end

local function hideParts()
    for _, h in ipairs(sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_shape, 0)) do
        local name = sim.getObjectAlias(h)
        if HIDE[name] or (HIDE_SIDE[name] and sim.getObjectMatrix(h, -1)[4] > SIDE_X) then
            local layer = sim.getObjectInt32Param(h, sim.objintparam_visibility_layer)
            sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0)
            hidden[#hidden + 1] = {h = h, layer = layer}
        end
    end
    print('[CameraViews] hid ' .. #hidden .. ' parts that block the views')
end

function sysCall_init()
    local okH, errH = pcall(hideParts)
    if not okH then print('[CameraViews] could not hide the blocking parts: ' .. tostring(errH)) end
    local source = sim.getObject('/DefaultCamera', {noError = true})
    if not source or source == -1 then
        source = sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_camera, 0)[1]
    end
    if not source then print('[CameraViews] no camera found in this scene') return end
    local tip = sim.getObject('/UR5_tip', {noError = true})

    for _, v in ipairs(VIEWS) do
        if v.onTool and (not tip or tip == -1) then
            print('[CameraViews] skipped ' .. v.name .. ': /UR5_tip not found')
        else
            local ok, err = pcall(openView, v, source, tip)
            print('[CameraViews] ' .. v.name .. (ok and ' view opened' or (' view failed: ' .. tostring(err))))
        end
    end
end

function sysCall_cleanup()
    for _, o in ipairs(hidden) do pcall(sim.setObjectInt32Param, o.h, sim.objintparam_visibility_layer, o.layer) end
    for _, f in ipairs(floats) do pcall(sim.floatingViewRemove, f) end
    for _, c in ipairs(cams) do pcall(sim.removeObjects, {c}) end
end
