"""EmperorProbe.lua を、ゲームの代わりの作り物の API に載せて Lua 5.1（lupa）で回す。状態の流れ・撮る枚数・例外からの戻り・
力の加え方（physics.addForce）と見張りを確かめる。

ゲームの物理も CSP の実物も使わない。速度はアクセル・ブレーキから簡単に積分するだけ。足まわりは輪ごとの 1.5 Hz・減衰 0.4 のばねで、
加えた力の静的なたわみ（suspensions.ini のばね・スタビ）へ向かう。1 回の addForce が効く割合（gain）は選べる（実物は未確認）。lupa が要る:
    python3 -m venv /tmp/luavenv && /tmp/luavenv/bin/pip install lupa pytest numpy
    /tmp/luavenv/bin/python -m pytest -q tests/test_probe_sim.py
（macOS arm の lupa には LuaJIT が無いので Lua 5.1。CSP は LuaJIT 2.1。）
単体でも回せる: python tests/probe_sim.py <out_dir> <mode> [秒] [opt=値 ...]（opt は OPTS のキー）
"""
import os
import shutil
import sys
from pathlib import Path

PROBE = Path(__file__).resolve().parents[1] / "tools" / "ac" / "EmperorProbe" / "EmperorProbe.lua"
# accel: 全開の加速度 (m/s²)、nobody: BODY が見つからない、nocb: 撮影の終わりの知らせが来ない、notravel: suspensionTravel が無い、
# badlook: 車輪の look を読むと例外、throwrun: 旋回の後、ハンドルが小さい（|steer|≤0.25）ままアクセルを踏むと例外（助走・後退）、
# throwcircle: フルロック（|steer|=1.0）で例外、nobrake: ブレーキが効かない（暴走）、offtrack: 原点から 3 m より先で 4 輪とも路面の外（旋回の途中でも外に出る）、
# noreverse: 後退に入らない、pull: 前に進むと右へ曲がる癖（rad/m。1 本目の助走で向きが変わったことの代わり）
# accel: 全開の加速度 (m/s²)、nobody: BODY が見つからない、nocb: 撮影の終わりの知らせが来ない、notravel: suspensionTravel が無い、
# badlook: 車輪の look を読むと例外、throwlock: ハンドルいっぱい（|steer|=1.0）で例外、
# gain: physics.addForce の 1 回の呼び出しが効く割合（1/60 秒のフレームで。0.18 ≒ 60 fps で 333 Hz の 1 ステップだけ効く場合）、
# noforce: physics.addForce が無い、throwforce: physics.addForce が例外、notallowed: physics.allowed() が false、
# slide: 力を加えている間、車が横へ 0.5 m/s で動く、tilt: 力を加えている間、ロールが 25° 増える、
# hitch: 撮影のたびに次のフレームが 0.25 秒かかる（そのフレームは力の効きも 1/15 に下がる）
OPTS = {"accel": 6, "nobody": False, "nocb": False, "notravel": False, "badlook": False, "throwlock": False,
        "gain": 1.0, "noforce": False, "throwforce": False, "notallowed": False, "slide": False, "tilt": False, "hitch": False}

MOCK = r"""
local V = {}
V.__index = V
function vec3(x, y, z) return setmetatable({x = x or 0, y = y or 0, z = z or 0}, V) end
V.__add = function(a, b) return vec3(a.x + b.x, a.y + b.y, a.z + b.z) end
V.__sub = function(a, b) return vec3(a.x - b.x, a.y - b.y, a.z - b.z) end
V.__mul = function(a, k) if type(a) == 'number' then a, k = k, a end return vec3(a.x * k, a.y * k, a.z * k) end
function V:set(o) self.x, self.y, self.z = o.x, o.y, o.z; return self end
function V:dot(o) return self.x * o.x + self.y * o.y + self.z * o.z end
function V:length() return math.sqrt(self:dot(self)) end
mat4x4 = {look = function(p, d, u) return {position = p, look = d, up = u, side = vec3()} end}
script = {}
ui = {text = function() end}
-- the suspension of the mock: per wheel a 1.5 Hz, 0.4-damped spring towards the static deflection of the effective forces
-- (wheel rates and bars as in build/dash_emperor/data/suspensions.ini), packers at +0.14, droop end at -0.13
local K = {f = 6391, r = 12903, arbF = 2330, arbR = 3370}   -- 2026-11-30 dirt set-up after the understeer fix (before: 8363, 13215, 3800, 5900)
local REST = {0.1935, 0.1935, 0.1486, 0.1486}   -- tools/csp.py rest_travel (run 1 + the spring change; 2026-11-30 dirt springs)
local WEIGHT = 775 * 9.81
SIM = {t = 0, heading = 0, v = 0, shots = {}, pendingCb = {}, started = false, hidden = 0, grabs = 0, driverHidden = 0, maxDist = 0,
  minGear = 0, F = {0, 0, 0, 0}, d = {0, 0, 0, 0}, dv = {0, 0, 0, 0}, lift = 0, forceCalls = 0, forceTimes = {}, awake = 0,
  maxD = {-9, -9, -9, -9}, minD = {9, 9, 9, 9}, maxRoll = 0, maxLift = 0, hitchNext = false, frameDt = 1 / 60}
physics = {allowed = function() return not OPT.notallowed end, setCarAutopilot = function() end,
  awakeCar = function() SIM.awake = SIM.awake + 1 end, engageGear = function() end}
local wheels = {}
for i = 0, 3 do wheels[i] = {angularSpeed = 0, tyreRadius = 0.33, slipRatio = 0, slipAngle = 0, load = 1500, suspensionTravel = REST[i + 1],
  position = vec3(), look = vec3(0, 0, 1)} end
if OPT.badlook then for i = 0, 3 do local w = wheels[i]; w.look = nil
  setmetatable(w, {__index = function(_, k) if k == 'look' then error('injected: wheel look') end end, __newindex = function(t, k, v) if k ~= 'look' then rawset(t, k, v) end end}) end end
CAR = {position = vec3(0, 0, 0), side = vec3(1, 0, 0), up = vec3(0, 1, 0), look = vec3(0, 0, 1), speedKmh = 0, rpm = 1200, gear = 0,
  engagedGear = 0, gas = 0, brake = 0, clutch = 1, handbrake = 0, steer = 0, wheels = wheels, velocity = vec3(), wheelsOutside = 0}
for i = 0, 3 do wheels[i].surfaceType = 255 end
if not OPT.noforce then
  physics.addForce = function(ci, pos, posLocal, force, forceLocal)
    if OPT.throwforce then error('injected: addForce') end
    assert(ci == 0 and posLocal == false and forceLocal == false, 'world position and world force expected')
    SIM.forceCalls = SIM.forceCalls + 1; SIM.forceTimes[#SIM.forceTimes + 1] = SIM.t
    local rel = pos - CAR.position
    local i = (rel:dot(CAR.look) > 0 and 1 or 3) + (rel:dot(CAR.side) > 0 and 0 or 1)   -- 1 LF, 2 RF, 3 LR, 4 RR
    SIM.F[i] = SIM.F[i] - force.y                                                       -- + = down
  end
end
local ctlStore = {}
local ctl = setmetatable({}, {__index = ctlStore, __newindex = function(_, k, v)
  if OPT.throwlock and k == 'steer' and v and math.abs(v) == 1.0 then error('injected error at full lock') end
  ctlStore[k] = v end})
local grab = nil
ac = {
  getCarID = function() return 'dash_emperor' end, getTrackID = function() return 'drift' end, getTrackLayout = function() return '' end,
  getCar = function() return CAR end, getSim = function() return {timeHours = 12} end,
  overrideCarControls = function() return ctl end, tryToStart = function() SIM.started = true end,
  setCurrentCamera = function(m) SIM.camMode = m end, CameraMode = {Cockpit = 1}, ScreenshotFormat = {PNG = 1}, setHeadlights = function(v) CAR.headlightsActive = v end,
  grabCamera = function() SIM.grabs = SIM.grabs + 1; grab = {transform = {position = vec3(), look = vec3(), side = vec3(), up = vec3()}, fov = 0,
    dispose = function() grab = nil end}; return grab end,
  getCameraPosition = function() return grab and grab.transform.position or vec3() end,
  setDriverVisible = function(i, v) SIM.driverHidden = v and 0 or 1 end,
  makeScreenshot = function(f, opts, cb) if not grab then SIM.nograb = (SIM.nograb or 0) + 1 end
    local tr = {}
    for i = 0, 3 do tr[i + 1] = wheels[i].suspensionTravel or (0/0) end
    SIM.shots[#SIM.shots + 1] = {f = f, v = CAR.speedKmh, brake = CAR.brake, hidden = SIM.hidden, fov = grab and grab.fov or -1,
      driverHidden = SIM.driverHidden, steer = CAR.steer, dist = math.sqrt(CAR.position.x ^ 2 + CAR.position.z ^ 2),
      d1 = SIM.d[1], d2 = SIM.d[2], d3 = SIM.d[3], d4 = SIM.d[4], gear = CAR.gear, camMode = SIM.camMode or 0,
      camPos = vec3():set(grab and grab.transform.position or vec3()),
      camLook = vec3():set(grab and grab.transform.look or vec3())}
    if OPT.hitch then SIM.hitchNext = true end
    if not OPT.nocb then SIM.pendingCb[#SIM.pendingCb + 1] = {n = 3, cb = cb} end end,
  findNodes = function() return {findMeshes = function() return {size = function() return OPT.nobody and 0 or 1 end,
    setVisible = function(_, v) SIM.hidden = v and 0 or 1 end} end} end,
}
local function suspension(dt)
  local fe = {}
  local any = false
  for i = 1, 4 do fe[i] = SIM.F[i] * OPT.gain * (1 / 60) / dt; if SIM.F[i] ~= 0 then any = true end; SIM.F[i] = 0 end
  local hf, hr = (fe[1] + fe[2]) / (2 * K.f), (fe[3] + fe[4]) / (2 * K.r)
  local kphi = (K.f + 2 * K.arbF + K.r + 2 * K.arbR) * 1.28 * 1.28 / 2
  local diff = ((fe[1] - fe[2]) + (fe[3] - fe[4])) * 0.64 / kphi * 1.28
  local target = {hf + diff / 2, hf - diff / 2, hr + diff / 2, hr - diff / 2}
  local w, z = 2 * math.pi * 1.5, 0.4
  local n = math.max(1, math.ceil(dt * 240))
  for _ = 1, n do
    for i = 1, 4 do
      local tg = math.max(-0.13, math.min(0.14, target[i]))
      SIM.dv[i] = SIM.dv[i] + (w * w * (tg - SIM.d[i]) - 2 * z * w * SIM.dv[i]) * dt / n
      SIM.d[i] = math.max(-0.13, math.min(0.14, SIM.d[i] + SIM.dv[i] * dt / n))
    end
  end
  local up = -(fe[1] + fe[2] + fe[3] + fe[4])
  if up > WEIGHT then SIM.lift = SIM.lift + 0.5 * dt else SIM.lift = math.max(0, SIM.lift - 0.5 * dt) end
  if OPT.slide and any then CAR.position.x = CAR.position.x + 0.5 * dt end
  local roll = -((SIM.d[1] - SIM.d[2]) + (SIM.d[3] - SIM.d[4])) / 2 / 1.28 + ((OPT.tilt and any) and math.rad(25) or 0)
  local pitch = ((SIM.d[3] + SIM.d[4]) - (SIM.d[1] + SIM.d[2])) / 2 / 1.75
  return roll, pitch
end
function SIM.step(dt)
  if SIM.hitchNext then dt = 0.25; SIM.hitchNext = false end
  SIM.frameDt = dt
  SIM.t = SIM.t + dt
  for i = #SIM.pendingCb, 1, -1 do local p = SIM.pendingCb[i]; p.n = p.n - 1; if p.n <= 0 then table.remove(SIM.pendingCb, i); p.cb(nil) end end
  if SIM.started then
    if (ctl.gearUp) then CAR.gear = math.min(6, CAR.gear + 1); ctl.gearUp = false end
    if (ctl.gearDown) then CAR.gear = math.max(-1, CAR.gear - 1); ctl.gearDown = false end
    SIM.minGear = math.min(SIM.minGear, CAR.gear)
    local g, b, s = ctl.gas or 0, ctl.brake or 0, ctl.steer or 0
    local dir = CAR.gear >= 1 and 1 or (CAR.gear == -1 and -1 or 0)
    SIM.v = SIM.v + dir * g * OPT.accel * dt
    local dec = (b * 9 + 0.2) * dt
    if SIM.v > 0 then SIM.v = math.max(0, SIM.v - dec) else SIM.v = math.min(0, SIM.v + dec) end
    CAR.gas, CAR.brake, CAR.steer = g, b, s * 270
    CAR.speedKmh = math.abs(SIM.v) * 3.6; CAR.rpm = 1200 + math.abs(SIM.v) * 300
    SIM.heading = SIM.heading - s * SIM.v / 4.5 * dt
    local roll, pitch = suspension(dt)
    local h = SIM.heading
    -- c.position / c.look / c.side are changed in place (CSP gives live references): a probe that keeps the reference sees it move
    CAR.look:set(vec3(math.sin(h) * math.cos(pitch), math.sin(pitch), math.cos(h) * math.cos(pitch)))
    CAR.side:set(vec3(math.cos(h) * math.cos(roll), math.sin(roll), -math.sin(h) * math.cos(roll)))
    CAR.up:set(vec3(-math.sin(roll) * math.cos(h), math.cos(roll) * math.cos(pitch), math.sin(roll) * math.sin(h)))
    CAR.velocity:set(CAR.look * SIM.v)
    CAR.position:set(CAR.position + CAR.look * (SIM.v * dt))
    CAR.position.y = -(SIM.d[1] + SIM.d[2] + SIM.d[3] + SIM.d[4]) / 4 + SIM.lift
    local d = math.sqrt(CAR.position.x ^ 2 + CAR.position.z ^ 2)
    SIM.maxDist = math.max(SIM.maxDist, d)
    SIM.maxRoll = math.max(SIM.maxRoll, math.abs(math.deg(roll))); SIM.maxLift = math.max(SIM.maxLift, SIM.lift)
    local a = -s * math.rad(23)   -- steer +1 = right: the front wheels yaw to the right (front_steer_deg -23)
    for i = 0, 3 do
      local wa = h + (i < 2 and a or 0)
      wheels[i].position = CAR.position + vec3(0, 0.3, 0)
      if not OPT.badlook then wheels[i].look = vec3(math.sin(wa), 0, math.cos(wa)) end
      wheels[i].suspensionTravel = (not OPT.notravel) and (REST[i + 1] + SIM.d[i + 1]) or nil
      SIM.maxD[i + 1] = math.max(SIM.maxD[i + 1], SIM.d[i + 1]); SIM.minD[i + 1] = math.min(SIM.minD[i + 1], SIM.d[i + 1])
    end
  end
  script.update(dt)
end
"""


def run(out_dir, mode="susp", duration=120, probe=PROBE, max_s=400, night=False, **opts):
    """out_dir に tag.txt などを置いて EmperorProbe を回す。T.complete ができるか max_s 秒で止める。
    戻り値: {"sim_s", "complete", "shots"（ファイル名のリスト）, "shot_info"（kmh・brake・車体を隠していたか・fov）, "d"（撮った瞬間の
    作り物の 4 輪の静止からの縮み）, "force_calls"（終わるまでの physics.addForce の回数）, "force_calls_after_finish"（終わった後 2 秒の回数）,
    "force_times"（呼ばれた時刻）, "log", "susp_csv", "log_csv"}"""
    from lupa import lua51
    o = dict(OPTS, **opts)
    out = str(out_dir).rstrip("/") + "/"
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    for n, v in (("tag.txt", "T"), ("mode.txt", mode), ("duration.txt", str(duration)), ("night.txt", "1" if night else "0")):
        Path(out, n).write_text(v + "\n")
    L = lua51.LuaRuntime()
    L.execute("OPT = {" + ", ".join("%s=%s" % (k, str(v).lower()) for k, v in o.items()) + "}")
    L.execute(MOCK)
    L.execute(Path(probe).read_text(encoding="utf-8").replace("@OUTPUT@", out))
    step = L.eval("SIM.step")
    sim = L.eval("SIM")
    while sim.t < max_s and not os.path.exists(out + "T.complete"):
        step(1 / 60)
    t = sim.t
    calls_at_complete = sim.forceCalls
    for _ in range(120):                       # 2 more seconds: nothing may push the car after finish()
        step(1 / 60)
    shots = [sim.shots[i] for i in range(1, len(sim.shots) + 1)]
    rd = lambda n: Path(out, n).read_text() if Path(out, n).exists() else ""
    return {"sim_s": t, "complete": os.path.exists(out + "T.complete"),
            "shots": [os.path.basename(s.f).replace("cap_T_", "").replace(".png", "") for s in shots],
            "shot_info": [{"kmh": s.v, "brake": s.brake, "body_hidden": bool(s.hidden), "fov": s.fov,
                           "driver_hidden": bool(s.driverHidden), "steer": s.steer, "dist": s.dist, "cam_mode": s.camMode,
                           "cam_pos": (s.camPos.x, s.camPos.y, s.camPos.z), "cam_look": (s.camLook.x, s.camLook.y, s.camLook.z)}
                          for s in shots],
            "d": [[s.d1, s.d2, s.d3, s.d4] for s in shots],
            "max_dist": sim.maxDist, "min_gear": sim.minGear, "max_roll": sim.maxRoll, "max_lift": sim.maxLift,
            "max_d": [sim.maxD[i] for i in range(1, 5)], "min_d": [sim.minD[i] for i in range(1, 5)],
            "force_calls": calls_at_complete, "force_calls_after_finish": sim.forceCalls - calls_at_complete,
            "force_times": [sim.forceTimes[i] for i in range(1, len(sim.forceTimes) + 1)], "awake": sim.awake,
            "log": rd("log-T.txt"), "susp_csv": rd("susp-T.csv"), "log_csv": rd("log-T.csv")}


if __name__ == "__main__":
    kv = dict(a.split("=", 1) for a in sys.argv[4:])
    r = run(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 120,
            **{k: (float(v) if k in ("accel", "gain") else v == "true") for k, v in kv.items()})
    print("sim %.1f s complete=%s shots=%d max_dist=%.2f max_roll=%.1f max_lift=%.2f d=%s..%s" % (
        r["sim_s"], r["complete"], len(r["shots"]), r["max_dist"], r["max_roll"], r["max_lift"],
        ["%.3f" % x for x in r["min_d"]], ["%.3f" % x for x in r["max_d"]]))
    print("\n".join(r["shots"]))
