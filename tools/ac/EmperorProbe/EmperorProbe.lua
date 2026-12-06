-- Emperor probe (temporary; launch.ps1 removes it after each run). Active only when car 0 is dash_emperor.
-- Copied from ~/Documents/develop/ac_kanachu_bus/tools/ac/KanachuProbe/KanachuProbe.lua (game-tested there) and renamed.
-- Removed the bus-only parts (driver / mirror / F6 cameras, hiding the driver's head, hazard lights, skidpad, circleramp),
-- scaled the outside cameras for a 2.8 m car, set the shift points for this engine, and added the 'susp' mode.
-- mode.txt: drive (autopilot) / accel (full throttle, manual shifts) / circle (straight to 45 km/h, then full lock at ~10 km/h)
--           / susp (suspension photos of the standing car: still, pushed down, pulled up, rolled both ways, full lock both ways;
--           see the SUSP section below; then the steering wheel at 0 / +20 / +40 / +90 / +270 / -270 deg from the driver's seat)
--           / steer (standing, no force: the steering wheel at the angles of STEER_MODE_DEG from the driver's seat, then 'sweep':
--           the wheel turned at a constant SWEEP_DPS 0 -> +270 -> -270 -> 0 while 'eyedown' shoots every SWEEP_DT; see SWEEP below).
-- Logs t,x,y,z,kmh,rpm,gear,roll,pitch,... at 10 Hz from the very start (still phase included) to log-<tag>.csv.
-- drive/accel/circle: screenshots (chase / side / front34 / cockpit) while still, every 30 s of driving, and at the end.
-- night.txt = 1 (NIGHT=1): headlights on, the 'rear' view is added to those shots, and drive mode ends with the LAMP shots
-- (brake pressed / released, see LAMP below). Every 'saved' line has the measured brake and headlightsActive.
local CAR = 'dash_emperor'
local enabled = ac.getCarID(0) == CAR
local SHOT_TIMEOUT = 8   -- seconds; a screenshot job never blocks driving or finishing longer than this
local output = '@OUTPUT@'   -- launch.ps1 replaces this with the run folder (<user>/Documents/emperor-validation/) when it installs the app
local function readLine(name, default)
  local f = io.open(output..name,'r'); if not f then return default end
  local l = f:read('*l'); f:close(); return l and l:gsub('%s+$','') or default
end
local runTag = readLine('tag.txt','run')
local mode = readLine('mode.txt','drive')
local duration = tonumber(readLine('duration.txt','30')) or 30
local night = readLine('night.txt','0') == '1'
local WAIT = 5
local elapsed, started, done, driveStart = 0, false, false, 0
local lastDbg, lastFlags, lastLights
local lastLog, nextShot, shotJob, grabbed, endShot = 0, nil, nil, nil, false
local function record(t) local f=io.open(output..'log-'..runTag..'.txt','a'); if f then f:write(t..'\n'); f:close() end end
local function csv(t) local f=io.open(output..'log-'..runTag..'.csv','a'); if f then f:write(t..'\n'); f:close() end end
local function suspCsv(t) local f=io.open(output..'susp-'..runTag..'.csv','a'); if f then f:write(t..'\n'); f:close() end end
-- Error lines: the same message is written at most once a second; the repeats are counted and written as one line later.
local errLast, errLastT, errSkipped = nil, -9, 0
local function flushErr() if errSkipped > 0 then record(string.format('(same error %d more times)', errSkipped)); errSkipped = 0 end end
local function logErr(msg)
  if msg == errLast and elapsed - errLastT < 1 then errSkipped = errSkipped + 1; return end
  flushErr(); record(msg); errLast = msg; errLastT = elapsed
end
local function finish() done=true; if grabbed then pcall(function() grabbed:dispose() end); grabbed = nil end
  flushErr(); record('complete'); local f=io.open(output..runTag..'.complete','w'); if f then f:write('ok'); f:close() end end
if enabled then
  record('loaded '..runTag..' mode='..mode..' track='..tostring(ac.getTrackID())..' car='..tostring(ac.getCarID(0)))
  record('layout='..tostring(select(2, pcall(ac.getTrackLayout)))..' physics.allowed='..tostring(select(2, pcall(physics.allowed))))
  csv('t,x,y,z,kmh,rpm,gear,roll,pitch,gas,brake,clutch,handbrake,req_gear,engaged_gear,steer_deg,front_steer_deg,cam_x,cam_y,cam_z,'
    ..'w0_kmh,w0_slipratio,w0_slipangle,w0_load,w1_kmh,w1_slipratio,w1_slipangle,w1_load,'
    ..'w2_kmh,w2_slipratio,w2_slipangle,w2_load,w3_kmh,w3_slipratio,w3_slipangle,w3_load,'
    ..'w0_travel,w1_travel,w2_travel,w3_travel,force_lf,force_rf,force_lr,force_rr')
  if mode == 'susp' then suspCsv('t,state,wheel,susp_travel,kmh,d_travel,force_n,front_steer_deg,disp_m,roll_deg,pitch_deg') end
end
-- susp and steer both stand still and run the state machine of the SUSP section (steer only with its own SEQ, no force states)
local standing = mode == 'susp' or mode == 'steer'
function script.windowMain() ui.text('Emperor probe') end

-- Car space = kn5 space: a point p = {x, y, z} is c.position + c.side * x + c.up * y + c.look * z.
-- c.position is the model origin (SDK: "corresponds to 0 coordinate in its model space") = the ground below the midpoint of the axles.
-- c.side points to the car's LEFT (bus run 091041), the same as kn5 +x.
local function carPoint(c, p) return c.position + c.side * p[1] + c.up * p[2] + c.look * p[3] end
local function cross(a, b) return {a[2]*b[3]-a[3]*b[2], a[3]*b[1]-a[1]*b[3], a[1]*b[2]-a[2]*b[1]} end
local function norm(a) local l = math.sqrt(a[1]*a[1]+a[2]*a[2]+a[3]*a[3]); return {a[1]/l, a[2]/l, a[3]/l} end
local function releaseCamera() if grabbed then pcall(function() grabbed:dispose() end); grabbed = nil end end
-- Point the grabbed camera from pos at tgt (world). The basis is set explicitly (AC: +x right, +y up, +z forward):
-- look = tgt - pos, side = up_world x look, up = look x side. (Bus run 090152: mat4x4.look gave upside-down images, so it is only a fallback.)
local function applyCamera(pos, tgt, fov)
  if not grabbed then grabbed = ac.grabCamera('emperor probe') end
  if not grabbed then return nil end
  local look = norm({tgt.x - pos.x, tgt.y - pos.y, tgt.z - pos.z})
  local side = norm(cross({0, 1, 0}, look))
  local up = cross(look, side)
  local t = grabbed.transform
  local ok = pcall(function()
    t.position:set(pos); t.look:set(vec3(look[1], look[2], look[3]))
    t.side:set(vec3(side[1], side[2], side[3])); t.up:set(vec3(up[1], up[2], up[3]))
    grabbed.transform = t
  end)
  if not ok then grabbed.transform = mat4x4.look(pos, tgt - pos, vec3(0, 1, 0)) end
  grabbed.fov = fov
  return pos, look, up
end

-- Car scale: the whole car is scaled uniformly about the origin (ground under the midpoint of the axles), 2026-11-29.
-- Same value as "scale" in tools/spec.json (this app cannot read it; tests/test_probe_cameras.py checks they are equal).
-- The lengths in VIEW, WHEEL_AT, SUSPCAM, ALLCAM and FORCE_Y are written at scale 1 (the 2.8 m car) and multiplied by it.
local CAR_SCALE = 1.3
local function scaled(v) local o = {}; for i, x in ipairs(v) do o[i] = x * CAR_SCALE end; return o end

-- Generic outside views (drive / accel / circle), sized for a 2.8 m x 1.55 m car at scale 1 (the bus used 16 m / 12 m).
-- 'rear' is in the day shots too (the red tail-lamp lenses of request 04e by day)
local CAMS = {'chase', 'side', 'front34', 'cockpit', 'rear'}
local NATIVE = {cockpit = true}
local VIEW = {
  chase   = {p = {0, 2.2, -6.0}, t = {0, 0.6, 0}, fov = 50},
  side    = {p = {5.5, 1.0, 0},  t = {0, 0.5, 0}, fov = 45},    -- from the car's left
  front34 = {p = {3.5, 1.5, 3.5}, t = {0, 0.5, 0}, fov = 45},   -- ahead-left
  -- low behind, slightly left, at the rear lamps (kn5 y 0.93, z -1.49 at scale 1.3 = 0.715, -1.143 here; tools/lights.py)
  rear    = {p = {0.5, 0.85, -3.6}, t = {0, 0.68, -1.0}, fov = 35},
}
for _, v in pairs(VIEW) do v.p = scaled(v.p); v.t = scaled(v.t) end
local function setCamera(name)
  if name == 'cockpit' then ac.setCurrentCamera(ac.CameraMode.Cockpit)
  elseif not grabbed then grabbed = ac.grabCamera('emperor probe') end
end
local function externalCam(name, c)
  local v = VIEW[name]; if not v then return end
  return applyCamera(carPoint(c, v.p), carPoint(c, v.t), v.fov)
end
local function startShots(label, cams) if not shotJob then shotJob = {label=label, cams=cams or CAMS, i=0, wait=0, pending=false, age=0} end end
local function stepShots(dt, c)
  local j = shotJob; if not j then return end
  j.age = j.age + dt
  if j.age > SHOT_TIMEOUT * #j.cams then record('shots aborted '..j.label); releaseCamera(); shotJob = nil; return end
  if j.cam and not NATIVE[j.cam] then pcall(externalCam, j.cam, c) end   -- keep aiming, also while the PNG is being written
  if j.pending then return end
  if not j.cam then
    j.i = j.i + 1
    if j.i > #j.cams then releaseCamera(); shotJob = nil; return end
    j.cam = j.cams[j.i]; j.wait = 0.6
    local ok, err = pcall(setCamera, j.cam); if not ok then record('camerr '..j.cam..' '..tostring(err)) end
    if not NATIVE[j.cam] then pcall(externalCam, j.cam, c) end
  end
  j.wait = j.wait - dt
  if j.wait > 0 then return end
  j.pending = true
  local name = string.format('%s_%s', j.label, j.cam)
  local camName = j.cam
  local ok, err = pcall(ac.makeScreenshot, output..'cap_'..runTag..'_'..name..'.png', {format=ac.ScreenshotFormat.PNG, accumulation=false}, function(e)
    local cp = ac.getCameraPosition()
    local cc = ac.getCar(0) or c
    record(string.format('saved %s err=%s cam=%.2f,%.2f,%.2f car=%.2f,%.2f,%.2f steer_deg=%.1f brake=%.2f handbrake=%.2f headlights=%s kmh=%.1f gear=%d', name, tostring(e), cp.x, cp.y, cp.z, c.position.x, c.position.y, c.position.z, cc.steer, cc.brake, cc.handbrake, tostring(cc.headlightsActive), cc.speedKmh, cc.gear))
    if not NATIVE[camName] then releaseCamera() end      -- AC's own camera shots must not be taken through the grabbed camera
    j.pending = false; j.cam = nil end)
  if not ok then
    record('shoterr '..name..' '..tostring(err))
    if not NATIVE[camName] then releaseCamera() end
    j.pending = false; j.cam = nil
  end
end

-- LAMP (night drive only): after the 'end' shots the autopilot is switched off and the controls are overridden every frame.
-- 'lamp_brake': gas 0, brake 1 until the car stands (or LAMP_STOP_MAX s), then LAMP_SETTLE s (CSP emissive LAG 0.8) and the shots;
-- 'lamp_off': brake 0 with the handbrake on (AC lights the brake lamps from the brake pedal only; the course is a hill), LAMP_SETTLE s,
-- then the shots. Comparing lamp_brake_rear with lamp_off_rear tells whether only LIGHT_BRAKE_* lights up with the brake.
-- 'lamp_dark': as lamp_off with the headlights switched off: the dials and needles must go dark with them (AC's cockpit camera;
-- run 232737 showed the four dials readable in it with the lights on, so no separate close-up camera). Its 'chase' is the base for the
-- red on the road behind (no brake, no lights).
-- 'lamp_reverse': lights still off, brake 0 and handbrake on (as lamp_dark, so only the gear differs), gearDown pulses every LAMP_SHIFT_DT s until car.gear = -1 (reverse; at
-- most LAMP_SHIFT_MAX s, the 'lamp' line logs the gear reached), then LAMP_SETTLE s and the shots: the reverse lamps (white) only.
local LAMP_SETTLE, LAMP_STOP_MAX, LAMP_SHIFT_DT, LAMP_SHIFT_MAX = 1.5, 6, 0.4, 12
local LAMP_SEQ = {
  {label = 'lamp_brake', brake = 1, handbrake = 0, cams = {'rear', 'chase', 'front34'}},
  {label = 'lamp_off',   brake = 0, handbrake = 1, cams = {'rear', 'chase', 'cockpit'}},
  {label = 'lamp_dark',  brake = 0, handbrake = 1, lights = false, cams = {'cockpit', 'rear', 'chase'}},
  {label = 'lamp_reverse', brake = 0, handbrake = 1, lights = false, gear = -1, cams = {'rear', 'chase'}},
}
local lamp = nil   -- nil = not started; {i = step, t0 = start of the step, shooting = shots started}
local function lampOverride()
  local ctl = ac.overrideCarControls(0); if not ctl then return end
  local st = LAMP_SEQ[lamp.i]; if not st then return end
  ctl.combineAxis = false
  ctl.steer = 0; ctl.gas = 0; ctl.brake = st.brake
  pcall(function() ctl.handbrake = st.handbrake end)
  local car = ac.getCar(0)
  if st.lights == false and car.headlightsActive then pcall(ac.setHeadlights, false) end
  ctl.gearUp = false; ctl.gearDown = false
  if st.gear and car.gear ~= st.gear and elapsed - (lamp.shiftT or -9) >= LAMP_SHIFT_DT then
    lamp.shiftT = elapsed
    if car.gear > st.gear then ctl.gearDown = true else ctl.gearUp = true end
  end
end
local function lampDark() return lamp ~= nil and LAMP_SEQ[lamp.i] ~= nil and LAMP_SEQ[lamp.i].lights == false end

-- susp mode: the force commanded at each corner in the last frame (N, + = down); 0 in the other modes
local forceUsed = {LF = 0, RF = 0, LR = 0, RR = 0}
-- Gear convention (CSP): car.gear 0 = neutral, -1 = reverse, 1 = first. reqGear is what this probe last asked for.
local reqGear = 0
local function wheelCols(w)
  local ok, str = pcall(function()
    return string.format('%.3f,%.4f,%.3f,%.0f', w.angularSpeed * w.tyreRadius * 3.6, w.slipRatio, w.slipAngle, w.load) end)
  return ok and str or 'nan,nan,nan,nan'
end
-- SUSP_TRAVEL of one wheel: CSP Lua ac.StateWheel.suspensionTravel (m). The SDK definition has no description; the CSP wiki
-- documents the SUSP_TRAVEL animation input only as "suspension travel, four values, meters". Its zero point and sign are
-- not documented: the susp run is what tells them (still vs braking vs circle). nan if it cannot be read.
local function travel(c, i)
  local ok, v = pcall(function() return c.wheels[i].suspensionTravel end)
  return (ok and type(v) == 'number') and v or 0/0
end
local function frontSteerDeg(c)   -- actual front wheel yaw relative to the car body (deg, + = to the left of travel), mean of both front wheels
  local function yaw(v) return math.atan2(v.x, v.z) end
  local d = 0
  for i = 0, 1 do
    local a = yaw(c.wheels[i].look) - yaw(c.look)
    a = math.atan2(math.sin(a), math.cos(a)); d = d + a
  end
  return math.deg(d / 2)
end
local function rollDeg(c) return math.deg(math.atan2(c.side.y, c.up.y)) end
local function pitchDeg(c) return math.deg(math.asin(math.max(-1, math.min(1, c.look.y)))) end

local function sample(c, t)
  local base = string.format('%.2f,%.3f,%.3f,%.3f,%.2f,%.0f,%d,%.3f,%.3f', t, c.position.x, c.position.y, c.position.z, c.speedKmh, c.rpm, c.gear, rollDeg(c), pitchDeg(c))
  local okx, ext = pcall(function()
    local cam = ac.getCameraPosition()
    return string.format('%.3f,%.3f,%.3f,%.3f,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f', c.gas, c.brake, c.clutch, c.handbrake, reqGear, c.engagedGear, c.steer, frontSteerDeg(c), cam.x, cam.y, cam.z)
  end)
  if not okx then ext = 'nan,nan,nan,nan,0,0,nan,nan,nan,nan,nan' end
  local tr = string.format('%.4f,%.4f,%.4f,%.4f', travel(c, 0), travel(c, 1), travel(c, 2), travel(c, 3))
  return base..','..ext..','..wheelCols(c.wheels[0])..','..wheelCols(c.wheels[1])..','..wheelCols(c.wheels[2])..','..wheelCols(c.wheels[3])..','..tr
    ..string.format(',%.0f,%.0f,%.0f,%.0f', forceUsed.LF, forceUsed.RF, forceUsed.LR, forceUsed.RR)
end

-- Manual driving (run 7 of the bus showed the autopilot holds the brake at 1.0 and overrides gas, so it cannot measure the car).
-- Shift points for this engine (tools/spec.json: idle 1200, power peak 8500, limiter 9000). The bus used 2300 / 900.
local UP_RPM, DOWN_RPM = 8000, 2500
local lastPulse = -10
local function shiftLogic(ctl, c)
  if elapsed - lastPulse < 0.8 then return end
  if c.gear < 1 then ctl.gearUp = true; reqGear = c.gear + 1; lastPulse = elapsed
  elseif c.rpm > UP_RPM and c.gear < 6 then ctl.gearUp = true; reqGear = c.gear + 1; lastPulse = elapsed
  elseif c.rpm < DOWN_RPM and c.gear > 1 and c.speedKmh > 1 then ctl.gearDown = true; reqGear = c.gear - 1; lastPulse = elapsed end
end
local function accelControl(c)
  local ctl = ac.overrideCarControls(0); if not ctl then return end
  ctl.combineAxis = false
  ctl.steer = 0; ctl.gas = 1.0; ctl.brake = 0
  shiftLogic(ctl, c)
end
-- circle: phase A = straight full-throttle run to 45 km/h (gives 0-40 km/h time and rpm), phase B = slow down to ~10 km/h, then full lock.
-- steer > 0 turned right on the bus (run 100217); this car's STEER_RATIO is negative, so front_steer_deg in the csv tells the real side.
local phase = 'A'
local function circleControl(c)
  local ctl = ac.overrideCarControls(0)
  if not ctl then return end
  ctl.combineAxis = false
  local kmh = c.speedKmh
  if phase == 'A' and (kmh >= 45 or elapsed - driveStart > 25) then phase = 'B'; record('phase B at '..string.format('%.1f', elapsed - driveStart)) end
  if phase == 'A' then
    ctl.steer = 0; ctl.gas = 1.0; ctl.brake = 0
  else
    ctl.steer = (kmh < 13) and 1.0 or 0           -- full lock only once slow (the steer value is -1..1)
    ctl.gas = kmh < 10 and 0.35 or 0
    ctl.brake = kmh > 12 and 0.5 or 0
  end
  shiftLogic(ctl, c)
end

---------------------------------------------------------------------------------------------------------------------------
-- SUSP mode (from run 3): the car stays where it spawned and the suspension is moved by vertical forces on the car body
-- (CSP physics.addForce), not by driving (run 1 left the asphalt, run 2's circle hit the wall on the left after ~6 m).
-- States, in this order (each: hold steady, then one close-up per wheel LF, RF, LR, RR plus one whole-car oblique 'all'):
--   still      : brake on, steer 0, no force. The travels at its photos are the rest values the force states aim from.
--   bump       : push the body down until every wheel is TARGET_LO..TARGET_HI m more compressed than at rest
--                (the packers act at rest + 0.182 front / 0.195 rear: tools/physics.py PACKER_RANGE = static deflection + travel x share)
--   droop      : pull the body up until every wheel is TARGET_LO..TARGET_HI m less compressed (wheels may just leave the ground)
--   roll_left  : left side down, right side up (a couple: no net vertical force) until travel(left) - travel(right) is
--                TARGET_LO..TARGET_HI on both axles; roll_right is the mirror image
--   lock_left / lock_right : no force, standing, steer -1 / +1 (steer +1 turns right: run 1, front_steer_deg -23.0)
-- = 7 states x 5 = 35 photos: cap_<tag>_susp_<state>_<LF|RF|LR|RR|all>.png
-- Then the steering-wheel states (no force, standing; see STEER_SHOT below): the wheel at 0, +20, +40, +90, +270, -270 deg
-- (+ = right), each shot from the driver's seat twice: AC's own cockpit camera and 'eyedown' (from the driver's eye towards the
-- wheel hub, both hands in view) = 6 x 2 = 12 photos: cap_<tag>_steer_<p|m><deg, 3 digits>_<cockpit|eyedown>.png. They check how
-- the driver's hands (they follow the wheel only up to 40 deg; steer.ksanim holds the 40 deg pose beyond that) sit on the rim beyond 40 deg.
-- No susp-<tag>.csv rows for them (the 'saved' line has steer_deg = the measured wheel angle); body and driver stay visible.
-- Throughout: gas 0, brake 1, gear left in neutral (this mode never shifts; the car starts in neutral, run 2 'gear=0').
--
-- Force API (CSP Lua SDK type definitions; copy of 2023-04 in github.com/dabinn/ac-lua-sdk-api, ac_apps/lib.lua):
--   physics.addForce(carIndex, position, posLocal, force, forceLocal)   (line 9850) "Adds force to a car" (N);
--     posLocal / forceLocal false = world position / world vector
--   physics.awakeCar(carIndex)   (line 9842) "Stops car from sleeping"
--   physics.allowed()            (line 9883) "Returns true if script can affect physics engine" (run 2 log: true for this app)
-- How long one call acts is NOT documented. CSP's own scripts re-add a steady force every physics step (CspDebug's
-- CarDebugWorker.lua in a physics worker; the CSP wiki's jet example in a car physics script), and CspDebug's one-off
-- "Do a jump" adds car.mass * 1000 N once from the app: about a 0.46 m hop if it acts for one 333 Hz physics step (the
-- physics rate: CSP wiki 'Other Things - Custom AI', "Data is read at 333 Hz"), ~14 m
-- if for a whole 60 fps frame. So one call per frame from this app probably gives commanded * (frame rate / 333) on
-- average (a guess). The commanded force is therefore only a starting point: each channel's scale is adapted from the
-- measured travel, multiplicatively (the time to the target depends only weakly on that gain: from entering the state to
-- the first photo 2.0 s at gain 1, 5.6 s at 0.18, 6.7 s at 0.08 in tests/probe_sim.py), from 1 (the force the
-- springs need if the call acted all the time) up to S_MAX. Forces are re-added every frame; not calling = released.
-- World positions and world vertical vectors are used: CspDebug converts model points with car.graphicsToPhysicsTransform
-- before passing local ones, so the "car coordinates" of addForce are the physics body's, not the kn5's.
--
-- Guards (every frame of every state but 'done'; not in the settle pause that follows an abort): moved > GUARD_DIST m
-- horizontally from the spawn point, |roll| or |pitch| > GUARD_DEG, body origin raised > GUARD_LIFT m, the force call
-- unavailable or throwing, the travel moving the wrong way or not at all: no force from that frame on, brake, log
-- 'abort <state> <why>', SETTLE_S pause, next state (a guard that still holds then aborts the next state too, so the run
-- goes on to 'done' and finish()). Without the force call or without the rest travels the force states are skipped.
-- Logged at each photo: 4 rows of susp-<tag>.csv (t,state,wheel,susp_travel,kmh, then d_travel = travel - rest,
-- force_n = the force commanded at that wheel's corner (+ = down, per call), front_steer_deg, disp_m (horizontal distance
-- from the spawn point), roll_deg, pitch_deg) and a 'saved' line in log-<tag>.txt with the same plus the scales, the band,
-- the force the springs imply from the measured travel, and the frame time.
-- The close-ups are fixed to the car body (car space), not to the wheel, so the wheel's own movement shows in the photo.
-- The box body (mesh BODY) and the driver (ac.setDriverVisible) are hidden during the close-ups. The body is only 0.26 m wide
-- (inside every hardpoint, 2026-11-29), so the arms, dampers and springs stay visible even if hiding fails; the log lines
-- 'body meshes found=' and 'driver hide' record which happened.
--
-- Static wheel centres in car space (tools/hardpoints.wheel_centre -> kn5: x = -bx, y = bz, z = by; at scale 1: track 1.28,
-- WB 1.75, tyre radius 0.315 front / 0.355 rear; multiplied by CAR_SCALE below). tests/test_probe_cameras.py checks these and the
-- camera below against spec.json.
local WHEEL_AT = {LF = {0.64, 0.315, 0.875}, RF = {-0.64, 0.315, 0.875}, LR = {0.64, 0.355, -0.875}, RR = {-0.64, 0.355, -0.875}}
for k, v in pairs(WHEEL_AT) do WHEEL_AT[k] = scaled(v) end
local WHEEL_INDEX = {LF = 0, RF = 1, LR = 2, RR = 3}
local WHEEL_NAMES = {'LF', 'RF', 'LR', 'RR'}
-- Close-up camera, relative to the wheel's static centre. out = outwards (away from the car's centre line), fwd = along the car
-- away from the car's middle (front wheels: ahead of the wheel; rear wheels: behind it), up = up.
-- Front wheels mostly from the front, rear wheels mostly from behind (the mirror image): about 13 deg outwards of straight ahead /
-- behind, 25 deg down, 1.6 m away. From the side the tyre covers the arms (they end 0.10 m inside the wheel centre), while the
-- arms swing in the plane seen from the front / back. Run 1 shot the rear wheels from the front and the seated driver covered
-- them, so they are shot from behind now. tests/test_probe_cameras.py counts the arm / damper / shaft points the tyre leaves visible.
-- The target is aimIn inwards of the wheel centre and aimUp above it (between the ball joints and the damper's top mount).
local SUSPCAM = {out = 0.10, up = 0.80, fwd = 1.40, aimIn = 0.22, aimUp = 0.12, fov = 45}
local ALLCAM = {p = {3.0, 1.6, 3.2}, t = {0, 0.45, 0}, fov = 40}   -- whole car, ahead-left, body visible
for _, k in ipairs({'out', 'up', 'fwd', 'aimIn', 'aimUp'}) do SUSPCAM[k] = SUSPCAM[k] * CAR_SCALE end
ALLCAM.p = scaled(ALLCAM.p); ALLCAM.t = scaled(ALLCAM.t)
local SUSP_CAMS = {'LF', 'RF', 'LR', 'RR', 'all'}
local SUSP_CAM_HIDES = {LF = true, RF = true, LR = true, RR = true}   -- the close-ups hide the body and the driver
local STILL_HOLD, SHOT_SETTLE = 3.0, 0.6
local FLIP_DEG = 35

-- Force sizing (tests/test_probe_forces.py recomputes these from tools/physics.py). SUSP_K: wheel rates (SPRING_RATE, N/m; AC's
-- SPRING_RATE is the rate at the wheel) and anti-roll bars (ARB, N/m) of build/dash_emperor/data/suspensions.ini.
local SUSP_K = {f = 6391, r = 12903, arbF = 2330, arbR = 3370}
local AIM, TARGET_LO, TARGET_HI = 0.10, 0.08, 0.13   -- m from rest: aimed at / the band every wheel (axle for roll) must be in
local DEAD_LO, DEAD_HI = 0.09, 0.115                  -- the scales are left alone in between
-- Force per corner (N). Heave: k * AIM on each wheel of the axle (an axle needs 2 k AIM: front 1278, rear 2581;
-- together 0.51 of the car's weight 775 kg * 9.81). Roll: wheel L down by AIM/2 and R up by AIM/2 needs k * AIM/2 from the
-- spring plus arb * AIM from the bar on each wheel (assuming AC's bar force = ARB * (travel_L - travel_R)): front 553, rear 982.
-- 2026-11-30 the suspension was set up for dirt (springs 1.15 / 1.30 Hz front / rear, bars from 6.0 deg of roll per g with 36 %
-- of the roll stiffness at the front, 48 % before the understeer fix; tools/physics.py PHYS). Before that (x1.30 refit): 8363 / 13215
-- and bars 3800 / 5900.
local FORCE = {heaveF = SUSP_K.f * AIM, heaveR = SUSP_K.r * AIM,
               rollF = (SUSP_K.f + 2 * SUSP_K.arbF) * AIM / 2, rollR = (SUSP_K.r + 2 * SUSP_K.arbR) * AIM / 2}
local FORCE_Y = 0.45 * CAR_SCALE   -- height of the force points in car space (the CG height, tools/physics.py PHYS cg_height);
                                   -- they sit above each wheel centre. AIM / TARGET_* / DEAD_* / GUARD_* are not scaled: the spring
                                   -- rates are about the same as at scale 1, the band stays below the packers (0.182 / 0.195 m from
                                   -- rest), and 2 k AIM must stay below 0.8 of the weight
local RAMP_S, STEADY_S, REACH_MAX_S, SHOT_GATE_S, SETTLE_S = 1.0, 1.0, 12, 2.0, 1.5
local KA, S_MAX, S_MIN, CUT, DT_MAX = 0.8, 12, 0.05, 0.7, 0.05   -- adaptation rate (1/s), scale limits, cut when over the band
local GUARD_DIST, GUARD_DEG, GUARD_LIFT = 1.0, 20, 0.20
local WRONG_WAY, NO_RESPONSE_SCALE, NO_RESPONSE_M, BAD_S = 0.03, 4, 0.01, 1.0
local LOCK_HOLD, LOCK_DEG, LOCK_MAX_S = 1.5, 20, 4
local SUSP_SEQ = {'still', 'bump', 'droop', 'roll_left', 'roll_right', 'lock_left', 'lock_right',
                  'steer_p000', 'steer_p020', 'steer_p040', 'steer_p090', 'steer_p270', 'steer_m270', 'done'}
local FORCE_STATE = {bump = {mode = 'heave', sign = 1}, droop = {mode = 'heave', sign = -1},
                     roll_left = {mode = 'roll', sign = 1}, roll_right = {mode = 'roll', sign = -1}}
local LOCK_STEER = {lock_left = -1.0, lock_right = 1.0}
-- Steering-wheel states: the wheel angle (deg, + = right) is put in as ctl.steer = deg / STEER_WHEEL_LOCK (car.ini STEER_LOCK =
-- tools/physics.py PHYS steer_lock_wheel; tests/test_probe_cameras.py checks). Run 143012: ctl.steer -1 gave car.steer -270 at once.
-- Linear in between is assumed, so the photos wait until the measured car.steer is within STEER_TOL of the target for STEER_HOLD
-- (at most LOCK_MAX_S, then shot anyway; the 'saved' line tells the real angle).
local STEER_WHEEL_LOCK = 270
local STEER_SHOT = {steer_p000 = 0, steer_p020 = 20, steer_p040 = 40, steer_p090 = 90, steer_p270 = 270, steer_m270 = -270}
local STEER_HOLD, STEER_TOL = 1.5, 1.0
-- steer mode: the same steering-wheel states (two photos each) at these angles, then 'sweep', then 'done' (no 'still', no force).
-- 0 is the reference; 36..50 both ways: the seam at HAND_FOLLOW_DEG = 40 (tools/cockpit_points.py), where the hands stop following
-- the wheel; 120..140 and 210..230 both ways: beyond 40 the wheel turns inside the hands held at the 40 deg pose, so one of the three
-- spokes (at 3, 6 and 9 o'clock at 0) reaches a gripping hand at +130 (left hand), +220 (both), -130 (right hand) and -220 (both).
local STEER_MODE_DEG = {0, 36, 38, 40, 42, 44, 50, -36, -38, -40, -42, -44, -50,
                        120, 130, 140, 210, 220, 230, -120, -130, -140, -210, -220, -230}
local STEER_SEQ = {}
for _, d in ipairs(STEER_MODE_DEG) do
  local name = string.format('steer_%s%03d', d < 0 and 'm' or 'p', math.abs(d))
  STEER_SEQ[#STEER_SEQ + 1] = name; STEER_SHOT[name] = d
end
STEER_SEQ[#STEER_SEQ + 1] = 'sweep'; STEER_SEQ[#STEER_SEQ + 1] = 'done'
local SEQ = mode == 'steer' and STEER_SEQ or SUSP_SEQ
local STEER_CAMS = {'cockpit', 'eyedown'}
-- 'eyedown': from the driver's eye towards the steering wheel hub, in kn5 space (tools/cockpit_points.py DRIVER_EYE and STEER_HUB;
-- already for the x1.30 car, so not multiplied by CAR_SCALE). The hub is 0.49 m away and 30 deg below; the rim (radius 0.162 m)
-- and the hands fill about 40 deg of the 60 deg view.
local EYEDOWN = {p = {0.0, 1.2180845, -0.039407}, t = {0.0, 0.9744, 0.3851}, fov = 60}

local function suspCamPose(cam)
  if cam == 'all' then return ALLCAM.p, ALLCAM.t, ALLCAM.fov end
  if cam == 'eyedown' then return EYEDOWN.p, EYEDOWN.t, EYEDOWN.fov end
  local w = WHEEL_AT[cam]
  local s = w[1] > 0 and 1 or -1          -- outward sign along kn5 x (left wheels +x)
  local f = w[3] > 0 and 1 or -1          -- front wheels: ahead (+z), rear wheels: behind (-z)
  local pos = {w[1] + s * SUSPCAM.out, w[2] + SUSPCAM.up, w[3] + f * SUSPCAM.fwd}
  local tgt = {w[1] - s * SUSPCAM.aimIn, w[2] + SUSPCAM.aimUp, w[3]}
  return pos, tgt, SUSPCAM.fov
end

-- BODY_MESHES begin (generated by tools/probe_bodies.py)
local BODY_MESHES = {
  "Bonnet centre", "Bonnet return L", "Bonnet return R", "Bonnet shoulder L",
  "Bonnet shoulder R", "Canopy crown", "Cockpit sail infills", "Cowl return flanges",
  "End fence outside L", "End fence outside R", "Engine cowl crown L", "Engine cowl crown R",
  "Engine cowl shoulder L", "Engine cowl shoulder R", "Engine cowl side L", "Engine cowl side R",
  "Formed windscreen", "Front cheek infill L", "Front cheek infill R", "Headlamp optical glass L",
  "Headlamp optical glass R", "Headlight lens prisms", "INTERIOR_PLACEHOLDER", "Intake bellows",
  "Intake moulding", "Intake shadow", "Intake throat", "Lens concentric prisms",
  "Mainplane lower skin", "Mainplane upper skin", "Nose chin", "Quarter glazing -1",
  "Quarter glazing 1", "Quarter window seals", "Rear roof seal", "Remote air intake",
  "Scoop plinth", "Scuttle bridge", "Scuttle shelf L", "Scuttle shelf R",
  "Side panel joints", "Side shell L", "Side shell R", "Side shell folded lips",
  "Side shell inner faces", "Side shell rear returns", "Silencer outlet recess", "Sill extractor apertures",
  "Tail lamp castings", "Tail light flutes BRAKE_L", "Tail light flutes BRAKE_R", "Tail light flutes REVERSE_L",
  "Tail light flutes REVERSE_R", "Tail light flutes TAIL_L", "Tail light flutes TAIL_R", "Windscreen clamping bands",
  "Windscreen retaining bead", "Wing fence edge", "Wing fence liners",
}
-- BODY_MESHES end

-- Hide / show the body. Box model: mesh BODY (one mesh). Exterior model: no BODY, so every mesh named in BODY_MESHES (paint / plastic_white /
-- canopy_blue / glass_light + body trim; wheels, tyres, rims and suspension stay). CSP's own scripts use ac.findNodes('carRoot:0'):findMeshes(name).
local bodyRef = nil      -- nil = not looked up yet, false = not available; else a list of mesh refs
local function setBodyVisible(visible)
  if bodyRef == nil then
    local root
    local okRoot = pcall(function() root = ac.findNodes('carRoot:0') end)
    local ok, ref = pcall(function() return root:findMeshes('BODY') end)
    local n = 0
    if ok and ref then pcall(function() n = ref:size() end) end
    if n >= 1 and n <= 2 then
      bodyRef = {ref}
      record(string.format('body meshes found=%d ok=%s mode=BODY', n, tostring(ok)))
    else
      local refs, hidden = {}, 0
      for _, name in ipairs(BODY_MESHES) do
        local ok2, r = pcall(function() return root:findMeshes(name) end)
        local c = 0
        if ok2 and r then pcall(function() c = r:size() end) end
        if c >= 1 then refs[#refs + 1] = r; hidden = hidden + c end
      end
      if hidden > 0 then bodyRef = refs else bodyRef = false end
      record(string.format('body meshes found=%d of %d names mode=LIST ok=%s%s', hidden, #BODY_MESHES, tostring(okRoot),
        bodyRef and '' or ' BODY_HIDE_UNAVAILABLE'))
    end
  end
  if bodyRef then for _, r in ipairs(bodyRef) do pcall(function() r:setVisible(visible) end) end end
end
-- Hide / show the driver model (CSP: ac.setDriverVisible(carIndex, isVisible), "could also be used for screenshots").
-- Run 2: 'driver hide ok=true'. The first call's result is logged; if it fails it is not called again.
local driverHide = nil   -- nil = not tried yet, false = failed
local function setDriverVisible(visible)
  if driverHide == false then return end
  local ok, err = pcall(function() ac.setDriverVisible(0, visible) end)
  if driverHide == nil then driverHide = ok; record('driver hide ok='..tostring(ok)..(ok and '' or ' '..tostring(err))) end
end

-- Where the car spawned (copied by component: c.position may be a live reference).
local home = nil
local function disp(c) if not home then return 0 end local dx, dz = c.position.x - home.x, c.position.z - home.z; return math.sqrt(dx * dx + dz * dz) end
local function lift(c) if not home then return 0 end return c.position.y - home.y end
local function safeSteer(c) local ok, v = pcall(frontSteerDeg, c); return ok and v or 0/0 end

-- The state machine. sp.state = SEQ[sp.k]; phases: still: hold / force states: push -> release -> settle /
-- lock states: steer -> settle / done. 'shooting' = the five photos of the state are being taken (within push or steer).
local sp = {k = 1, state = 'still', phase = 'hold', t0 = 0, i = 0, errs = 0, shooting = false, scale = {f = 1, r = 1, x = 1},
            ramp = 0, bandT = nil, reached = false, cutT = {}, badT = {}, gateT = 0, dtSum = 0, dtN = 0, dt = 0}
local SUSP_MAX_ERRS = 3   -- this many errors in a row in one state: give the state up and go to the next
local function suspLog(msg) record(string.format('susp %.1f %s', elapsed - driveStart, msg)) end
local rest, restSum, restN = nil, {LF = 0, RF = 0, LR = 0, RR = 0}, 0   -- rest travel per wheel (mean of the still photos)
local forceDead = nil    -- why the force call cannot be used (nil = usable so far)

local function forceAvailable()
  if forceDead then return false, forceDead end
  local t = type(physics) == 'table' and type(physics.addForce) or 'nil'
  if t ~= 'function' and t ~= 'cdata' then return false, 'physics.addForce missing' end
  local ok, allowed = pcall(physics.allowed)
  if not ok or allowed ~= true then return false, 'physics.allowed()='..tostring(allowed) end
  return true
end
local function deltas(c)   -- travel - rest per wheel (m, + = more compressed); nil if a value is missing
  if not rest then return nil end
  local d = {}
  for _, w in ipairs(WHEEL_NAMES) do
    local v = travel(c, WHEEL_INDEX[w])
    if v ~= v then return nil end
    d[w] = v - rest[w]
  end
  return d
end
-- Progress along the state's direction per scale key (m), whether every wheel (heave) / axle (roll) is in the band, and which
-- keys are beyond TARGET_HI somewhere.
local function measure(d, fs)
  local s = fs.sign
  if fs.mode == 'heave' then
    local band = true
    for _, w in ipairs(WHEEL_NAMES) do local x = s * d[w]; if x < TARGET_LO or x > TARGET_HI then band = false end end
    return {f = s * (d.LF + d.RF) / 2, r = s * (d.LR + d.RR) / 2}, band,
           {f = math.max(s * d.LF, s * d.RF) > TARGET_HI, r = math.max(s * d.LR, s * d.RR) > TARGET_HI}
  end
  local df, dr = s * (d.LF - d.RF), s * (d.LR - d.RR)
  local far = math.max(math.abs(d.LF), math.abs(d.RF), math.abs(d.LR), math.abs(d.RR)) > TARGET_HI
  return {x = (df + dr) / 2}, df >= TARGET_LO and df <= TARGET_HI and dr >= TARGET_LO and dr <= TARGET_HI,
         {x = far or math.max(df, dr) > TARGET_HI}
end
local function cornerForces(fs)   -- N per corner, + = down
  local a = fs.sign * sp.ramp
  if fs.mode == 'heave' then
    local f, r = a * sp.scale.f * FORCE.heaveF, a * sp.scale.r * FORCE.heaveR
    return {LF = f, RF = f, LR = r, RR = r}
  end
  local f, r = a * sp.scale.x * FORCE.rollF, a * sp.scale.x * FORCE.rollR
  return {LF = f, RF = -f, LR = r, RR = -r}
end
local awakeLogged = false
local function applyForces(c, F)
  for _, w in ipairs(WHEEL_NAMES) do
    local f = F[w]
    if f ~= 0 then
      local p = WHEEL_AT[w]
      physics.addForce(0, carPoint(c, {p[1], FORCE_Y, p[3]}), false, vec3(0, -f, 0), false)
      forceUsed[w] = f
    end
  end
  local ok, err = pcall(physics.awakeCar, 0)
  if not ok and not awakeLogged then awakeLogged = true; suspLog('awakeCar failed (forces still applied): '..tostring(err)) end
end
local function fmtForces() return string.format('LF:%.0f,RF:%.0f,LR:%.0f,RR:%.0f', forceUsed.LF, forceUsed.RF, forceUsed.LR, forceUsed.RR) end

local sshot = nil   -- the one susp photo in progress: {state, cam, settle, age, pending, firedAt, result}
local function startSuspShot(state, cam, settle)
  sshot = {state = state, cam = cam, settle = settle, age = 0, pending = false, result = nil}
end
local function endSuspShot()
  setBodyVisible(true); setDriverVisible(true); releaseCamera(); sshot = nil
end
local function writeSuspRows(state, c, t, extra)
  for _, w in ipairs(WHEEL_NAMES) do
    local tr = travel(c, WHEEL_INDEX[w])
    local d = (rest and tr == tr) and tr - rest[w] or 0/0
    suspCsv(string.format('%.2f,%s,%s,%.5f,%.2f,%.5f,%.0f,%.2f,%.3f,%.2f,%.2f', t, state, w, tr, c.speedKmh, d, forceUsed[w],
      extra.steer, extra.disp, extra.roll, extra.pitch))
  end
end
local function wheelHeights(c)   -- each wheel centre's height above the car origin along c.up (m); its change = the travel seen on the body
  local out = {}
  for _, w in ipairs(WHEEL_NAMES) do
    local ok, h = pcall(function() return (c.wheels[WHEEL_INDEX[w]].position - c.position):dot(c.up) end)
    out[#out + 1] = string.format('%s:%.4f', w, ok and h or 0/0)
  end
  return table.concat(out, ',')
end
local function forceInfo(c)   -- the force part of the 'saved' line
  local fs = FORCE_STATE[sp.state]
  if not fs then return 'force=none' end
  local d = deltas(c)
  local implied = 'n/a'
  if d then   -- the force the springs (and bars) carry for the measured travel, + = down
    implied = string.format('heave=F:%.0f,R:%.0f roll=F:%.0f,R:%.0f', SUSP_K.f * (d.LF + d.RF), SUSP_K.r * (d.LR + d.RR),
      (SUSP_K.f + 2 * SUSP_K.arbF) * (d.LF - d.RF) / 2, (SUSP_K.r + 2 * SUSP_K.arbR) * (d.LR - d.RR) / 2)
  end
  return string.format('force=%s scale=f:%.2f,r:%.2f,x:%.2f ramp=%.2f reached=%s implied=%s', fmtForces(), sp.scale.f, sp.scale.r,
    sp.scale.x, sp.ramp, tostring(sp.reached), implied)
end

-- Aims the camera every frame and fires once allowed.
-- Returns nil while busy, 'done' after the PNG callback, 'failed' on an error or a timeout.
local function stepSuspShot(dt, c, allowFire)
  local s = sshot
  s.age = s.age + dt
  if s.cam == 'cockpit' then
    -- AC's own cockpit camera, as in the drive mode's cockpit shots: no grabbed camera, switched once, then SHOT_SETTLE to settle
    if not s.camSet then
      s.camSet = true; releaseCamera()
      local ok, err = pcall(ac.setCurrentCamera, ac.CameraMode.Cockpit)
      if not ok then record('camerr susp cockpit '..tostring(err)) end
    end
  else
    local p, tg, fov = suspCamPose(s.cam)
    local ok, err = pcall(applyCamera, carPoint(c, p), carPoint(c, tg), fov)
    if not ok and not s.camErr then s.camErr = true; record('camerr susp '..s.cam..' '..tostring(err)) end
  end
  if SUSP_CAM_HIDES[s.cam] then setBodyVisible(false); setDriverVisible(false) end   -- re-applied every frame in case AC restores visibility
  if s.result then return s.result end
  -- timeouts: before firing, the settle time plus the in-band wait; once fired, SHOT_TIMEOUT from the moment of firing
  local late = s.firedAt and (elapsed - s.firedAt > SHOT_TIMEOUT) or (not s.firedAt and s.age > s.settle + SHOT_GATE_S + SHOT_TIMEOUT)
  if late then record('susp shot timeout '..s.state..' '..s.cam..(s.firedAt and ' (no screenshot callback)' or ' (never fired)')); s.result = 'failed'; return 'failed' end
  if s.pending or s.age < s.settle or not allowFire then return nil end
  s.pending = true; s.firedAt = elapsed
  local t = elapsed
  -- the log details are optional: an error here (e.g. a wheel field) must not stop the photo or leave the rows half done
  local extra = {steer = safeSteer(c), disp = disp(c), roll = 0/0, pitch = 0/0}
  pcall(function() extra.roll = rollDeg(c); extra.pitch = pitchDeg(c) end)
  local okI, info = pcall(function()
    return string.format('t=%.2f kmh=%.2f travel=%.4f,%.4f,%.4f,%.4f height=%s roll=%.2f pitch=%.2f front_steer_deg=%.1f steer_deg=%.1f gear=%d brake=%.2f disp=%.3f lift=%.3f dt=%.4f dtmean=%.4f %s',
      t, c.speedKmh, travel(c, 0), travel(c, 1), travel(c, 2), travel(c, 3), wheelHeights(c), extra.roll, extra.pitch, extra.steer, c.steer, c.gear, c.brake,
      extra.disp, lift(c), sp.dt, sp.dtN > 0 and sp.dtSum / sp.dtN or 0, forceInfo(c)) end)
  if not okI then info = string.format('t=%.2f disp=%.3f info_err=%s', t, extra.disp, tostring(info)) end
  if not STEER_SHOT[s.state] then writeSuspRows(s.state, c, t, extra) end   -- the steering-wheel photos add no susp-<tag>.csv rows
  if s.state == 'still' and rest == nil then   -- rest travel: the mean over the still photos
    local okR = true
    for _, w in ipairs(WHEEL_NAMES) do local v = travel(c, WHEEL_INDEX[w]); if v ~= v then okR = false else restSum[w] = restSum[w] + v end end
    if okR then restN = restN + 1 else restN = -99 end
  end
  local name = string.format(STEER_SHOT[s.state] and '%s_%s' or 'susp_%s_%s', s.state, s.cam)
  local okS, errS = pcall(ac.makeScreenshot, output..'cap_'..runTag..'_'..name..'.png', {format=ac.ScreenshotFormat.PNG, accumulation=false}, function(e)
    local cp = ac.getCameraPosition()
    record(string.format('saved %s err=%s %s cam=%.2f,%.2f,%.2f car=%.2f,%.2f,%.2f', name, tostring(e), info, cp.x, cp.y, cp.z, c.position.x, c.position.y, c.position.z))
    s.pending = false; s.result = 'done' end)
  if not okS then record('shoterr '..name..' '..tostring(errS)); s.pending = false; s.result = 'failed' end
  return s.result
end

-- Enters SEQ[k]. A force state that cannot push (no force call, no rest travels) is skipped right away.
local function enterState(k, c)
  while true do
    sp.k = k; sp.state = SEQ[k] or 'done'
    sp.t0 = elapsed; sp.i = 0; sp.errs = 0; sp.shooting = false; sp.scale = {f = 1, r = 1, x = 1}; sp.ramp = 0
    sp.bandT = nil; sp.reached = false; sp.cutT = {}; sp.badT = {}; sp.gateT = 0; sp.dtSum = 0; sp.dtN = 0; sp.steadyT = nil; sp.sw = nil
    local fs = FORCE_STATE[sp.state]
    if not fs then break end
    local ok, why = forceAvailable()
    if ok and not rest then why = 'no rest travel (suspensionTravel not readable while still)'; ok = false end
    if ok then break end
    suspLog(string.format('skip %s: %s', sp.state, tostring(why)))
    k = k + 1
  end
  sp.phase = (FORCE_STATE[sp.state] and 'push') or ((LOCK_STEER[sp.state] or STEER_SHOT[sp.state]) and 'steer')
    or (sp.state == 'still' and 'hold') or (sp.state == 'sweep' and 'sweep') or 'done'
  pcall(function() suspLog(string.format('enter %s disp=%.3f travel=%.4f,%.4f,%.4f,%.4f', sp.state, disp(c), travel(c, 0), travel(c, 1), travel(c, 2), travel(c, 3))) end)
end
local function nextState(c) enterState(sp.k + 1, c) end
-- Abort the current state: no force from now on (forces are re-added each frame), drop the photo, pause, go on.
local function abortState(c, why)
  sp.ramp = 0
  if sshot then pcall(endSuspShot); sshot = nil end
  pcall(releaseCamera)   -- the sweep keeps the camera grabbed between its photos
  pcall(function() suspLog(string.format('abort %s %s t=%.3f disp=%.3f roll=%.1f pitch=%.1f lift=%.3f', sp.state, why, elapsed, disp(c), rollDeg(c), pitchDeg(c), lift(c))) end)
  sp.errs = 0; sp.shooting = false
  sp.phase = 'settle'; sp.t0 = elapsed
end
local function guard(c)
  local d = disp(c)
  if d > GUARD_DIST then return string.format('moved %.2f m > %.1f', d, GUARD_DIST) end
  local r, p = rollDeg(c), pitchDeg(c)
  if math.abs(r) > GUARD_DEG then return string.format('roll %.1f deg > %d', r, GUARD_DEG) end
  if math.abs(p) > GUARD_DEG then return string.format('pitch %.1f deg > %d', p, GUARD_DEG) end
  local h = lift(c)
  if h > GUARD_LIFT then return string.format('lifted %.2f m > %.2f', h, GUARD_LIFT) end
  return nil
end
-- One photo per call while shooting; moves on once the last of the state's cameras is done. allowFire gates the next photo.
local function shoot(dt, c, allowFire)
  local cams = STEER_SHOT[sp.state] and STEER_CAMS or SUSP_CAMS
  if not sshot then
    sp.i = sp.i + 1
    if sp.i > #cams then return true end
    startSuspShot(sp.state, cams[sp.i], SHOT_SETTLE); sp.gateT = 0
  end
  local r = stepSuspShot(dt, c, allowFire)
  if r then if r == 'done' then sp.errs = 0 end; endSuspShot(); if sp.i >= #cams then return true end end
  return false
end

---------------------------------------------------------------------------------------------------------------------------
-- SWEEP (steer mode, after the angle states): the wheel is turned at a constant SWEEP_DPS along 0 -> +270 -> -270 -> 0
-- (SWEEP_PATH deg: 18 s at 60 deg/s) while 'eyedown' takes a photo every SWEEP_DT: cap_<tag>_sweep_<slot, 3 digits>_eyedown.png,
-- slot k at k * SWEEP_DT after the start, slots 0..SWEEP_SLOTS (73 photos; the last one with the wheel back at 0).
-- The angle depends only on the time since the start (it never waits for a photo), so the sweep has a fixed length: a photo is
-- fired in the first frame at or after its slot time when none is pending, and slots that pass while one is pending are skipped
-- ('sweep skip'). The camera is grabbed once for the whole sweep (the angle states release it after every photo and wait
-- SHOT_SETTLE, which would not fit SWEEP_DT). Before the start: steer 0 held STEER_HOLD (at most LOCK_MAX_S), camera aimed.
-- The 'saved' line has the slot time, the commanded angle, car.steer when fired and when the PNG callback came, and the longest
-- frame since the previous photo, to tell jumps of the animation from frame hitches of the probe. Body and driver stay visible.
local SWEEP_DPS, SWEEP_DT, SWEEP_PATH = 60, 0.25, 1080
local SWEEP_SLOTS = math.floor(SWEEP_PATH / SWEEP_DPS / SWEEP_DT + 0.5)
local function sweepAngle(u)   -- u = degrees turned since the start -> wheel angle (deg, + = right)
  if u <= 270 then return u elseif u <= 810 then return 540 - u elseif u <= SWEEP_PATH then return u - SWEEP_PATH end
  return 0
end
local function sweepControl(c, ctl, dt)
  local sw = sp.sw
  if not sw then sw = {k = 0, pending = false, shots = 0, skipped = 0, maxDt = 0}; sp.sw = sw end
  local okC, errC = pcall(applyCamera, carPoint(c, EYEDOWN.p), carPoint(c, EYEDOWN.t), EYEDOWN.fov)
  if not okC and not sw.camErr then sw.camErr = true; record('camerr sweep '..tostring(errC)) end
  sw.maxDt = math.max(sw.maxDt, dt)
  if not sw.start then
    ctl.steer = 0
    if math.abs(c.steer) > STEER_TOL then sp.steadyT = nil else sp.steadyT = sp.steadyT or elapsed end
    local held = elapsed - sp.t0
    if held >= LOCK_MAX_S or (sp.steadyT and elapsed - sp.steadyT >= STEER_HOLD) then
      sw.start = elapsed; sw.maxDt = 0
      suspLog(string.format('sweep start at steer_deg=%.1f after %.1f s: %d deg/s, a photo every %.2f s, slots 0..%d',
        c.steer, held, SWEEP_DPS, SWEEP_DT, SWEEP_SLOTS))
    else return end
  end
  local tt = elapsed - sw.start
  local target = sweepAngle(tt * SWEEP_DPS)
  ctl.steer = target / STEER_WHEEL_LOCK
  if sw.pending and elapsed - sw.firedAt > SHOT_TIMEOUT then
    record('sweep shot timeout '..sw.name..' (no screenshot callback)'); sw.pending = false
  end
  if not sw.pending and sw.k <= SWEEP_SLOTS then
    local slot = math.min(SWEEP_SLOTS, math.floor(tt / SWEEP_DT + 1e-6))
    if slot >= sw.k then
      if slot > sw.k then
        suspLog(string.format('sweep skip slots %d..%d (a photo was pending)', sw.k, slot - 1)); sw.skipped = sw.skipped + slot - sw.k
      end
      local name = string.format('sweep_%03d_eyedown', slot)
      local fireT, fireSteer, maxDt, start = elapsed, c.steer, sw.maxDt, sw.start
      sw.pending = true; sw.firedAt = elapsed; sw.name = name; sw.k = slot + 1; sw.maxDt = 0
      local okS, errS = pcall(ac.makeScreenshot, output..'cap_'..runTag..'_'..name..'.png', {format=ac.ScreenshotFormat.PNG, accumulation=false}, function(e)
        local okL = pcall(function()
          record(string.format('saved %s err=%s t=%.3f sweep_t=%.3f slot_t=%.2f target_deg=%.1f steer_deg=%.1f cb_steer_deg=%.1f cb_after=%.3f max_dt=%.4f disp=%.3f',
            name, tostring(e), fireT, fireT - start, slot * SWEEP_DT, target, fireSteer, c.steer, elapsed - fireT, maxDt, disp(c))) end)
        if not okL then record('saved '..name..' err='..tostring(e)) end
        sw.shots = sw.shots + 1
        if sw.name == name then sw.pending = false end   -- a late callback of a timed-out photo must not free a newer one
      end)
      if not okS then record('shoterr '..name..' '..tostring(errS)); sw.pending = false end
    end
  end
  if sw.k > SWEEP_SLOTS and not sw.pending then
    suspLog(string.format('sweep done: %d photos, %d slots skipped, %.1f s', sw.shots, sw.skipped, tt))
    releaseCamera(); nextState(c)
  end
end

local function suspControl(c, dt)
  local ctl = ac.overrideCarControls(0); if not ctl then return end
  ctl.combineAxis = false
  ctl.gas = 0; ctl.brake = 1; ctl.steer = 0
  for _, w in ipairs(WHEEL_NAMES) do forceUsed[w] = 0 end
  if math.abs(rollDeg(c)) > FLIP_DEG or elapsed - driveStart > duration then
    if elapsed - driveStart > duration then suspLog('timeout state='..sp.state..' phase='..sp.phase..' cam='..tostring(sshot and sshot.cam or SUSP_CAMS[sp.i]))
    else suspLog(string.format('abort roll=%.1f', rollDeg(c))) end
    if sshot then pcall(endSuspShot) end; finish(); return
  end
  if not home then
    home = {x = c.position.x, y = c.position.y, z = c.position.z}
    suspLog(string.format('home x=%.2f y=%.3f z=%.2f gear=%d', home.x, home.y, home.z, c.gear))
    sp.t0 = elapsed
    if mode == 'steer' then enterState(1, c) end   -- sp starts as susp's 'still'; steer starts at its first angle
  end
  sp.dt = dt; sp.dtSum = sp.dtSum + dt; sp.dtN = sp.dtN + 1
  if c.gear ~= 0 and elapsed - (sp.gearT or -9) > 2 then   -- never expected: this mode does not shift
    sp.gearT = elapsed; local ok = pcall(physics.engageGear, 0, 0); suspLog(string.format('gear=%d, engageGear(0) ok=%s', c.gear, tostring(ok)))
  end

  if sp.state == 'done' then
    if c.speedKmh < 0.5 or elapsed - sp.t0 > 5 then suspLog('all done'); finish() end
    return
  end
  if sp.phase == 'settle' then   -- no force; after an abort, a release or the lock photos
    if elapsed - sp.t0 >= SETTLE_S then nextState(c) end
    return
  end
  local why = guard(c)
  if why then abortState(c, why); return end

  if sp.state == 'still' then
    if elapsed - sp.t0 < STILL_HOLD then return end
    if shoot(dt, c, true) then
      if restN > 0 then
        rest = {}
        for _, w in ipairs(WHEEL_NAMES) do rest[w] = restSum[w] / restN end
        suspLog(string.format('rest travel LF=%.4f RF=%.4f LR=%.4f RR=%.4f (mean of %d photos)', rest.LF, rest.RF, rest.LR, rest.RR, restN))
      else suspLog('rest travel unavailable: the force states will be skipped') end
      nextState(c)
    end
    return
  end

  local steer = LOCK_STEER[sp.state]
  if steer then
    ctl.steer = steer
    if not sp.shooting then
      local held = elapsed - sp.t0
      local fsd = safeSteer(c)
      if held >= LOCK_MAX_S or (held >= LOCK_HOLD and math.abs(fsd) >= LOCK_DEG) then
        sp.shooting = true; suspLog(string.format('%s photos at front_steer_deg=%.1f after %.1f s', sp.state, fsd, held))
      else return end
    end
    if shoot(dt, c, true) then sp.phase = 'settle'; sp.t0 = elapsed; ctl.steer = 0 end
    return
  end
  if sp.state == 'sweep' then sweepControl(c, ctl, dt); return end
  local wheelDeg = STEER_SHOT[sp.state]
  if wheelDeg then   -- steering-wheel states: hold the wheel angle, then the two photos, then straight on to the next angle
    ctl.steer = wheelDeg / STEER_WHEEL_LOCK
    if not sp.shooting then
      local sw = c.steer
      if math.abs(sw - wheelDeg) > STEER_TOL then sp.steadyT = nil else sp.steadyT = sp.steadyT or elapsed end
      local held = elapsed - sp.t0
      if held >= LOCK_MAX_S or (sp.steadyT and elapsed - sp.steadyT >= STEER_HOLD) then
        sp.shooting = true; suspLog(string.format('%s photos at steer_deg=%.1f (target %d) after %.1f s', sp.state, sw, wheelDeg, held))
      else return end
    end
    if shoot(dt, c, true) then nextState(c) end
    return
  end

  local fs = FORCE_STATE[sp.state]
  if sp.phase == 'release' then
    sp.ramp = math.max(0, 1 - (elapsed - sp.t0) / RAMP_S)
  else
    sp.ramp = math.min(1, (elapsed - sp.t0) / RAMP_S)
  end
  local d = deltas(c)
  if not d then abortState(c, 'travel not readable'); return end
  local m, band, over = measure(d, fs)
  if sp.phase == 'push' and elapsed - sp.t0 >= RAMP_S then
    -- the travel going the wrong way, or not moving although the scale is large, for BAD_S in a row (a long screenshot frame
    -- lets the body spring back for a moment: that alone must not abort)
    for key, v in pairs(m) do
      local bad = (v < -WRONG_WAY and string.format('wrong way (%s %.3f m)', key, v))
        or (sp.scale[key] >= NO_RESPONSE_SCALE and v < NO_RESPONSE_M and string.format('no response (%s %.3f m at scale %.1f)', key, v, sp.scale[key]))
      if bad then
        sp.badT[key] = sp.badT[key] or elapsed
        if elapsed - sp.badT[key] >= BAD_S then abortState(c, bad); return end
      else sp.badT[key] = nil end
    end
    local frozen = sshot and sshot.pending   -- a long screenshot frame must not wind the scales up
    if not frozen then
      local dtc = math.min(dt, DT_MAX)
      for key, v in pairs(m) do
        local s = sp.scale[key]
        if over[key] then
          if elapsed - (sp.cutT[key] or -9) > 0.2 then s = s * CUT; sp.cutT[key] = elapsed end
        elseif v < DEAD_LO then s = s * math.exp(KA * dtc * math.min(1, (AIM - v) / AIM))
        elseif v > DEAD_HI then s = s * math.exp(-KA * dtc * math.min(1, (v - AIM) / AIM)) end
        sp.scale[key] = math.max(S_MIN, math.min(S_MAX, s))
      end
    end
    if band then sp.bandT = sp.bandT or elapsed else sp.bandT = nil end
  end
  local okF, errF = pcall(applyForces, c, cornerForces(fs))
  if not okF then forceDead = 'force call failed: '..tostring(errF); abortState(c, forceDead); return end
  if elapsed - (sp.ctlT or -9) >= 0.5 then
    sp.ctlT = elapsed
    local mm = {}
    for key, v in pairs(m) do mm[#mm + 1] = string.format('%s:%.4f', key, v) end
    table.sort(mm)
    suspLog(string.format('ctl %s %s m=%s band=%s scale=f:%.2f,r:%.2f,x:%.2f ramp=%.2f force=%s dt=%.4f', sp.state, sp.phase, table.concat(mm, ','),
      tostring(band), sp.scale.f, sp.scale.r, sp.scale.x, sp.ramp, fmtForces(), dt))
  end
  if sp.phase == 'release' then
    if sp.ramp <= 0 then sp.phase = 'settle'; sp.t0 = elapsed end
    return
  end
  if not sp.shooting then
    local steady = sp.bandT and elapsed - sp.bandT >= STEADY_S
    if steady or elapsed - sp.t0 > REACH_MAX_S then
      sp.shooting = true; sp.reached = steady and true or false
      suspLog(string.format('%s photos (%s) %s', sp.state, steady and 'in band' or 'band not reached in time', fmtForces()))
    else return end
  end
  -- each photo waits until the travel is in the band again (at most SHOT_GATE_S); if the band was never reached, no wait
  if not (sshot and sshot.pending) then sp.gateT = sp.gateT + dt end
  if shoot(dt, c, band or not sp.reached or sp.gateT > SHOT_GATE_S) then
    sp.phase = 'release'; sp.t0 = elapsed; sp.shooting = false
    suspLog(string.format('%s photos done, releasing', sp.state))
  end
end

-- An error inside suspControl (pcall in script.update): no force is added in that frame's remainder, the photo in progress is
-- dropped (it is taken again), and SUSP_MAX_ERRS errors in a row in one state give that state up (pause, then the next).
local function suspOnError(err)
  logErr('ctlerr '..tostring(err))
  pcall(function() local ctl = ac.overrideCarControls(0); if ctl then ctl.gas = 0; ctl.brake = 1; ctl.steer = 0 end end)
  if sshot then pcall(endSuspShot); sshot = nil; sp.i = math.max(0, sp.i - 1) end
  sp.errs = sp.errs + 1
  if sp.state == 'done' then finish(); return end
  if sp.errs >= SUSP_MAX_ERRS then
    pcall(suspLog, string.format('error: %s %s -> next state', sp.state, sp.phase))
    sp.ramp = 0; sp.errs = 0; sp.shooting = false; sp.phase = 'settle'; sp.t0 = elapsed
  end
end

function script.update(dt)
  if not enabled or done then return end
  elapsed = elapsed + dt
  local c = ac.getCar(0)
  if not c then return end
  if elapsed > duration + WAIT + 180 then record('timeout'); finish(); return end
  if elapsed - lastLog >= 0.1 then lastLog = elapsed
    local ok, line = pcall(sample, c, elapsed); csv(ok and line or ('err,'..tostring(line)))
  end
  if elapsed - (lastDbg or -1) >= 0.5 then lastDbg = elapsed
    pcall(function() local w2, w0 = c.wheels[2], c.wheels[0]
      record(string.format('dbg %.1f gas=%.2f brk=%.2f clu=%.2f hb=%.2f rr_slip=%.3f rr_w=%.1f fr_w=%.1f rr_load=%.0f fr_load=%.0f travel=%.4f,%.4f,%.4f,%.4f force=%.0f,%.0f,%.0f,%.0f',
        elapsed, c.gas, c.brake, c.clutch, c.handbrake, w2.slipRatio, w2.angularSpeed, w0.angularSpeed, w2.load, w0.load, travel(c, 0), travel(c, 1), travel(c, 2), travel(c, 3), forceUsed.LF, forceUsed.RF, forceUsed.LR, forceUsed.RR)) end) end
  if elapsed - (lastFlags or -9) >= 2 then lastFlags = elapsed
    pcall(function() record(string.format('flags %.1f pitLimiter=%s inPitlane=%s engLimiterOn=%s autoClutch=%s speedLimiter=%s gear=%d engaged=%d headlights=%s hour=%s',
      elapsed, tostring(c.speedLimiterInAction), tostring(c.isInPitlane), tostring(c.isEngineLimiterOn), tostring(c.autoClutch), tostring(c.speedLimiter), c.gear, c.engagedGear, tostring(c.headlightsActive), tostring((ac.getSim() or {}).timeHours))) end) end
  if night and not lampDark() and elapsed - (lastLights or -9) >= 1 and not c.headlightsActive then lastLights = elapsed; pcall(ac.setHeadlights, true) end
  if not started then
    -- susp shoots its own 'still' photos after the start (the steer override only works after ac.tryToStart)
    if elapsed > 3 and not nextShot and not standing then nextShot = 'still'; startShots('still') end
    if elapsed > WAIT then
      started = true; driveStart = elapsed; nextShot = 30
      ac.tryToStart(true)
      if mode == 'drive' then local ok, err = pcall(function() physics.setCarAutopilot(true) end); record('autopilot '..tostring(ok)..' '..tostring(err)) end
    end
    stepShots(dt, c); return
  end
  if standing then
    if shotJob then stepShots(dt, c); return end       -- let a generic job (none expected) finish first
    local ok, err = pcall(suspControl, c, dt)
    if not ok then suspOnError(err) end
    return                                             -- no periodic or 'end' shots: susp 35 + 12 photos, steer 25 x 2 + 73
  end
  if mode == 'circle' then local ok, err = pcall(circleControl, c); if not ok then logErr('ctlerr '..tostring(err)) end end
  if mode == 'accel' then local ok, err = pcall(accelControl, c); if not ok then logErr('ctlerr '..tostring(err)) end end
  if lamp then local ok, err = pcall(lampOverride); if not ok then logErr('lamperr '..tostring(err)) end end
  stepShots(dt, c)
  local t = elapsed - driveStart
  if not shotJob and not endShot and t >= nextShot and t < duration then startShots(string.format('t%03d', nextShot)); nextShot = nextShot + 30 end
  if t > duration and not shotJob then
    if not endShot then endShot = true; startShots('end')
    elseif night and mode == 'drive' and not (lamp and lamp.i > #LAMP_SEQ) then
      if not lamp then
        local ok, err = pcall(function() physics.setCarAutopilot(false) end); record('lamp autopilot off '..tostring(ok)..' '..tostring(err))
        lamp = {i = 1, t0 = elapsed, shooting = false}
      elseif lamp.shooting then
        lamp.i = lamp.i + 1; lamp.t0 = elapsed; lamp.shooting = false
      else
        local st = LAMP_SEQ[lamp.i]
        local wait = elapsed - lamp.t0
        local stood = (c.speedKmh < 1 or st.brake == 0 or wait > LAMP_STOP_MAX) and (not st.gear or c.gear == st.gear or wait > LAMP_SHIFT_MAX)
        if stood and not lamp.stoodT then lamp.stoodT = elapsed end
        if stood and elapsed - lamp.stoodT >= LAMP_SETTLE then
          record(string.format('lamp %s kmh=%.1f brake=%.2f handbrake=%.2f headlights=%s gear=%d wait=%.1f', st.label, c.speedKmh, c.brake, c.handbrake, tostring(c.headlightsActive), c.gear, wait))
          lamp.shooting = true; lamp.stoodT = nil; startShots(st.label, st.cams)
        end
      end
    else finish() end
  end
end
