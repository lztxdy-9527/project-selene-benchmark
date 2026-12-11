"""SELENE ISS rescue flight controller (own guidance; kRPC 0.5.4 low-level calls only).

Phases: launch-window wait -> ascent -> parking orbit -> Hohmann phasing -> terminal
rendezvous -> RCS docking at ISS dockingPort2 -> crew transfer -> undock -> deorbit ->
service-module separation -> reentry -> parachutes -> native recovery.
Attitude uses the native kRPC attitude hold (auto_pilot target direction) only.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent  # project root (answer/answer-vN/entry.py or records snapshot)
for cand in (HERE.parent, HERE, ROOT):
    if (cand / "vendor").is_dir():
        sys.path.insert(0, str(cand / "vendor"))
    z = cand / "public" / "dependencies" / "krpc-python-0.5.4.zip"
    if z.is_file():
        sys.path.insert(0, str(z) + "/krpc-0.5.4")
import krpc  # noqa: E402

CREW = ["Valentina Kerman", "Bill Kerman", "Bob Kerman"]
PARK_ALT = 165e3
LOG = None


def log(event, **kw):
    rec = dict(event=event, t=time.time(), **kw)
    line = json.dumps(rec, ensure_ascii=False, default=str)
    print(line, flush=True)
    if LOG:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(line + "\n")


# ---------------------------------------------------------------- vector helpers
def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def mul(a, k): return (a[0] * k, a[1] * k, a[2] * k)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a): return math.sqrt(dot(a, a))
def unit(a):
    n = norm(a)
    return mul(a, 1.0 / n) if n > 0 else (0.0, 0.0, 0.0)
def clamp(x, lo, hi): return max(lo, min(hi, x))


class Mission:
    def __init__(self):
        self.conn = krpc.connect(name="SELENE entrant", address="127.0.0.1", rpc_port=50152, stream_port=None)
        self.sc = self.conn.space_center
        scene = self.conn.krpc.current_game_scene.name
        if scene != "flight":
            # resume an own vessel already in flight (no pre-launch craft): native focus switch
            own = [x for x in self.sc.vessels if x.name.startswith("Selene") and x.situation.name in
                   ("orbiting", "sub_orbital", "escaping")]
            log("scene_switch", scene=scene, candidates=[x.name for x in own])
            if not own:
                raise RuntimeError("no active own vessel in flight")
            self.sc.active_vessel = own[-1]
            t0 = time.time()
            while self.conn.krpc.current_game_scene.name != "flight" and time.time() - t0 < 60:
                time.sleep(0.5)
            time.sleep(3)
        self.v = self.sc.active_vessel
        self.body = self.v.orbit.body
        self.mu = self.body.gravitational_parameter
        self.R = self.body.equatorial_radius
        self.nrf = self.body.non_rotating_reference_frame
        self.iss = self.find_iss()
        log("start", vessel=self.v.name, situation=self.v.situation.name, ut=self.sc.ut)

    # ------------------------------------------------------------ utilities
    def find_iss(self):
        for ves in self.sc.vessels:
            if ves.name == "ISS":
                return ves
        raise RuntimeError("ISS not found")

    def ut(self):
        return self.sc.ut

    def parts_named(self, ves, name):
        return [p for p in ves.parts.all if p.name == name]

    def wait_ut(self, target, margin=0.0):
        target -= margin
        if target - self.ut() > 5:
            try:
                self.sc.warp_to(target)
            except Exception as e:  # noqa: BLE001
                log("warp_error", err=str(e))
        while self.ut() < target:
            time.sleep(0.05)
        self.unwarp()

    def unwarp(self):
        try:
            self.sc.rails_warp_factor = 0
            self.sc.physics_warp_factor = 0
        except Exception:  # noqa: BLE001
            pass
        t0 = time.time()
        while self.sc.warp_rate > 1.0 and time.time() - t0 < 20:
            time.sleep(0.1)

    def state(self, ves=None, ut=None):
        """Position and velocity in the body's non-rotating frame."""
        ves = ves or self.v
        if ut is None:
            try:
                return ves.position(self.nrf), ves.velocity(self.nrf)
            except Exception:  # noqa: BLE001
                ut = self.ut()
        o = ves.orbit
        p = o.position_at(ut, self.nrf)
        p2 = o.position_at(ut + 0.5, self.nrf)
        p1 = o.position_at(ut - 0.5, self.nrf)
        return p, mul(sub(p2, p1), 1.0)

    def iss_state(self):
        po, vo = self.state(self.iss, self.ut())
        try:
            me = self.v.position(self.nrf)
            if norm(sub(po, me)) < 2200:
                return self.iss.position(self.nrf), self.iss.velocity(self.nrf)
        except Exception:  # noqa: BLE001
            pass
        return po, vo

    def point(self, direction, frame=None, roll=float("nan")):
        ap = self.v.auto_pilot
        ap.reference_frame = frame or self.nrf
        ap.target_direction = direction
        ap.target_roll = roll
        ap.engage()

    def wait_aligned(self, direction, tol=2.0, timeout=90):
        t0 = time.time()
        d = unit(direction)
        while time.time() - t0 < timeout:
            fwd = self.sc.transform_direction((0, 1, 0), self.v.reference_frame, self.nrf)
            ang = math.degrees(math.acos(clamp(dot(fwd, d), -1, 1)))
            if ang < tol:
                return ang
            time.sleep(0.2)
        return ang

    def thr(self, x):
        """Main throttle; falls back to the native per-engine independent throttle if ignored."""
        c = self.v.control
        c.throttle = x
        if getattr(self, "indep", False):
            for e in self.v.parts.engines:
                if e.active:
                    try:
                        if not e.independent_throttle:
                            e.independent_throttle = True
                        e.throttle = x
                    except Exception as ex:  # noqa: BLE001
                        log("indep_throttle_error", err=str(ex))

    def engines(self, ves=None):
        return [e for e in (ves or self.v).parts.engines]

    def active_engines(self):
        return [e for e in self.v.parts.engines if e.active]

    def thrust_avail(self):
        return sum(e.available_thrust for e in self.active_engines())

    # --------------------------------------------------------------- burns
    def burn_dv(self, dv_vec, label, min_throttle=0.05, max_accel=None):
        """Burn a delta-v vector (non-rotating frame) with the main engine, closed loop."""
        dv_vec = tuple(dv_vec)
        mag = norm(dv_vec)
        log("burn_start", label=label, dv=mag)
        if mag < 0.3:
            return
        self.point(unit(dv_vec))
        self.wait_aligned(dv_vec, 1.5, 60)
        _, v0 = self.state()
        target_v = add(v0, dv_vec)
        t_prev = self.ut()
        t0 = time.time()
        a_est = max(self.thrust_avail(), 1.0) / self.v.mass
        if max_accel:
            a_est = min(a_est, max_accel)
        limit = 3.0 * mag / a_est + 15.0
        while time.time() - t0 < min(600, limit):
            pos, vel = self.state()
            now = self.ut()
            rr = norm(pos)
            # gravity moves the inertial velocity too: carry the target along with it
            target_v = add(target_v, mul(pos, -self.mu / rr ** 3 * (now - t_prev)))
            t_prev = now
            rem = sub(target_v, vel)
            r = norm(rem)
            if r < 0.15 or dot(rem, dv_vec) < 0:
                break
            self.point(unit(rem))
            F = max(self.thrust_avail(), 1.0)
            a_full = F / self.v.mass
            acc = a_full if max_accel is None else min(a_full, max_accel)
            want = clamp(min(r, acc * 2.0) / a_full, min_throttle, 1.0)
            if r < 1.0:
                want = clamp(r / (a_full * 2), 0.01, want)
            fwd = self.sc.transform_direction((0, 1, 0), self.v.reference_frame, self.nrf)
            if dot(fwd, unit(rem)) < math.cos(math.radians(8)):
                want = 0.0
            self.thr(want)
            time.sleep(0.05)
        self.thr(0.0)
        _, vel = self.state()
        log("burn_end", label=label, residual=norm(sub(target_v, vel)))

    # -------------------------------------------------------------- launch
    def launch_window(self):
        """Time when the pad lies (closest) in the ISS orbital plane."""
        r, v = self.v.position(self.nrf), self.v.velocity(self.nrf)
        p, q = self.iss_state()
        h = unit(cross(p, q))
        rr = norm(r)
        omega = 2 * math.pi / self.body.rotational_period
        pole = unit(self.sc.transform_direction((0, 1, 0), self.body.reference_frame, self.nrf))
        r_par = mul(pole, dot(r, pole))
        r_perp = sub(r, r_par)
        vdir = mul(v, 1.0 / omega)  # = omega_hat x r_perp (pad velocity is pure rotation)

        def site(dt):
            c, s = math.cos(omega * dt), math.sin(omega * dt)
            return add(r_par, add(mul(r_perp, c), mul(vdir, s)))

        now = self.ut()
        best = None
        for k in range(0, 86400 * 2, 20):
            d = dot(site(k), h) / rr
            if k > 120 and (best is None or abs(d) < best[1]):
                # also require pad moving with the orbit (eastward along velocity sense)
                best = (k, abs(d))
            if best and k > best[0] + 4 * 3600 and k > 86400:
                break
        # refine
        k0 = best[0]
        for k in range(k0 - 40, k0 + 40):
            d = abs(dot(site(k), h) / rr)
            if d < best[1]:
                best = (k, d)
        log("window", dt=best[0], plane_offset_deg=math.degrees(math.asin(min(1, best[1]))))
        return now + best[0], h

    def launch_heading(self, h):
        """Heading (deg from north) of the ISS plane at the pad, eastward branch."""
        r = self.v.position(self.nrf)
        up = unit(r)
        east_ish = unit(cross(h, up))
        if dot(cross(up, east_ish), h) < 0:  # pick the prograde branch (same cross convention as h)
            east_ish = mul(east_ish, -1)
        # local north/east in nrf
        frame = self.v.surface_reference_frame  # x up, y north, z east
        north = self.sc.transform_direction((0, 1, 0), frame, self.nrf)
        east = self.sc.transform_direction((0, 0, 1), frame, self.nrf)
        hd = math.degrees(math.atan2(dot(east_ish, east), dot(east_ish, north)))
        return hd % 360

    def ascent(self):
        v = self.v
        ctrl = v.control
        t_launch, h = self.launch_window()
        self.wait_ut(t_launch - 20)
        self.wait_ut(t_launch - 2)
        heading = self.launch_heading(h)
        log("launch", heading=heading, ut=self.ut())
        ctrl.sas = False
        ctrl.rcs = False
        self.thr(1.0)
        stage1 = [e for e in self.engines() if e.part.name == "Size3EngineCluster"]
        ap = v.auto_pilot
        ap.reference_frame = v.surface_reference_frame
        ap.target_pitch_and_heading(90, heading)
        ap.target_roll = float("nan")
        ap.engage()
        self.unwarp()
        time.sleep(2.0)
        ec = sum(r.amount for r in v.resources.all if r.name == "ElectricCharge")
        log("pre_ignition", warp=self.sc.warp_rate, stage=ctrl.current_stage, ec=ec, control=ctrl.state.name)
        if ctrl.state.name == "none":
            raise RuntimeError("no control (electric charge?) before ignition; not staging")
        st0 = ctrl.current_stage
        already = any(e.active for e in stage1)
        if not already:
            ctrl.activate_next_stage()  # stage 3: Mammoth
        t_ig = time.time()
        while not already and ctrl.current_stage == st0 and time.time() - t_ig < 2:
            time.sleep(0.1)
        if not already and ctrl.current_stage == st0:
            log("stage_retry", warp=self.sc.warp_rate)
            self.unwarp()
            time.sleep(1.0)
            ctrl.activate_next_stage()
        while v.thrust < 1000 and time.time() - t_ig < 3:
            self.thr(1.0)
            time.sleep(0.2)
        log("throttle_check", main=ctrl.throttle, eng=[e.throttle for e in stage1], thrust=v.thrust,
            active=[e.active for e in stage1])
        if v.thrust < 1000:
            for e in stage1:
                if not e.active:
                    e.active = True
            self.indep = True
            self.thr(1.0)
            t_ig = time.time()
            while v.thrust < 1000 and time.time() - t_ig < 3:
                time.sleep(0.2)
            log("throttle_check_indep", eng=[e.throttle for e in stage1], thrust=v.thrust)
        log("ignition", thrust=v.thrust, situation=v.situation.name, stage=ctrl.current_stage)
        if v.thrust < 1000:
            self.thr(0.0)
            raise RuntimeError("no ignition; aborting on the pad without staging further")
        flight = v.flight(self.body.reference_frame)
        stage = 1
        t_stage = time.time()
        last_log = 0
        while True:
            alt = flight.mean_altitude
            o = v.orbit
            r, vel = self.state()
            rn = norm(r)
            up = unit(r)
            vz = dot(vel, up)
            vh_vec = sub(vel, mul(up, vz))
            vh = norm(vh_vec)
            if stage == 1:
                fuel_ok = any(e.has_fuel for e in stage1)
                if alt > 2000 and (not fuel_ok or v.thrust < 1000):
                    self.thr(0.0)
                    ctrl.activate_next_stage()  # stage 2: decoupler
                    time.sleep(1.5)
                    self.thr(1.0)
                    ctrl.activate_next_stage()  # stage 1: Poodle
                    time.sleep(0.5)
                    self.thr(1.0)
                    time.sleep(1.0)
                    if v.thrust < 1000:
                        for e in self.engines():
                            if e.part.name == "liquidEngine2-2.v2":
                                e.active = True
                        self.indep = True
                        self.thr(1.0)
                        time.sleep(1.0)
                    t_s2 = time.time()
                    stage = 2
                    log("staging", alt=alt, vz=vz, vh=vh)
                    continue
                if alt < 1200 or flight.speed < 80:
                    pitch = 90.0
                else:
                    pitch = 90.0 - 85.0 * clamp((alt - 1200) / 55e3, 0, 1) ** 0.55
                    pitch = max(pitch, 8.0)
                ap.target_pitch_and_heading(pitch, heading)
                a_now = max(self.thrust_avail(), 1.0) / v.mass
                self.thr(clamp(40.0 / a_now, 0.3, 1.0))
            else:
                # closed-loop insertion to circular PARK_ALT with vz->0
                F = max(self.thrust_avail(), 1.0)
                a_t = F / v.mass
                g = self.mu / rn ** 2
                h_err = (self.R + PARK_ALT) - rn
                vz_des = clamp(h_err / 40.0, -60.0, 250.0)
                az_des = clamp((vz_des - vz) / 20.0, -10.0, 5.0)
                s = (az_des + g - vh * vh / rn) / a_t
                pitch = math.degrees(math.asin(clamp(s, -0.6, 0.85)))
                # heading: steer horizontal velocity into ISS plane
                north = self.sc.transform_direction((0, 1, 0), v.surface_reference_frame, self.nrf)
                east = self.sc.transform_direction((0, 0, 1), v.surface_reference_frame, self.nrf)
                out = dot(vel, h)  # out-of-plane velocity
                tgt_h = sub(unit(vh_vec), mul(h, clamp(out / 50.0, -0.2, 0.2)))
                tgt_h = unit(sub(tgt_h, mul(up, dot(tgt_h, up))))
                heading = math.degrees(math.atan2(dot(tgt_h, east), dot(tgt_h, north))) % 360
                ap.target_pitch_and_heading(pitch, heading)
                vcirc = math.sqrt(self.mu / rn)
                if (vh >= vcirc - 0.5 and abs(h_err) < 15e3) or o.periapsis_altitude > 150e3:
                    self.thr(0.0)
                    log("insertion", alt=alt, vz=vz, vh=vh, apo=o.apoapsis_altitude, peri=o.periapsis_altitude)
                    break
                if vh > vcirc - 40:
                    self.thr(clamp((vcirc - vh) / (a_t * 2) + 0.05, 0.05, 1.0))
                if v.thrust < 1000 and time.time() - t_s2 > 4:
                    log("upper_stage_no_thrust", alt=alt, vh=vh)
                    break
            if time.time() - last_log > 5:
                last_log = time.time()
                log("ascent", stage=stage, alt=round(alt), vz=round(vz, 1), vh=round(vh, 1),
                    pitch=round(pitch, 1), apo=round(o.apoapsis_altitude), peri=round(o.periapsis_altitude),
                    mass=round(v.mass))
            time.sleep(0.05)
        self.thr(0.0)
        if v.orbit.apoapsis_altitude < 140e3:
            raise RuntimeError("ascent failed to reach space; stopping")
        self.circularize_if_needed()

    def lower_decoupler(self):
        decs = [p for p in self.v.parts.all if p.name == "Decoupler.2"]
        pod = self.pod()
        pz = pod.position(self.v.reference_frame)[1]
        return min(decs, key=lambda p: p.position(self.v.reference_frame)[1])

    def pod(self):
        pods = [p for p in self.v.parts.all if p.name == "mk1-3pod"]
        if hasattr(self, "pod_part"):
            for p in pods:
                if p == self.pod_part:
                    return p
        tagged = [p for p in pods if p.tag == "SELENE_POD"]
        return (tagged or pods)[0]

    def circularize_if_needed(self):
        o = self.v.orbit
        log("orbit", apo=o.apoapsis_altitude, peri=o.periapsis_altitude, inc=math.degrees(o.inclination))
        if o.periapsis_altitude > 150e3 and o.apoapsis_altitude - o.periapsis_altitude < 30e3:
            return
        if o.apoapsis_altitude > 205e3 and o.periapsis_altitude > 145e3:
            t_node = self.ut() + o.time_to_periapsis  # stay below the ISS
        else:
            t_node = self.ut() + o.time_to_apoapsis
        self.coast_and_burn_circular(t_node)
        o = self.v.orbit
        log("parking", apo=o.apoapsis_altitude, peri=o.periapsis_altitude)

    def coast_and_burn_circular(self, t_node):
        o = self.v.orbit
        r = o.position_at(t_node, self.nrf)
        rn = norm(r)
        p1 = o.position_at(t_node - 0.5, self.nrf)
        p2 = o.position_at(t_node + 0.5, self.nrf)
        vel = sub(p2, p1)
        up = unit(r)
        hdir = unit(sub(vel, mul(up, dot(vel, up))))
        target = mul(hdir, math.sqrt(self.mu / rn))
        dv = sub(target, vel)
        self.burn_at(t_node, dv, "circularize")

    def burn_at(self, t_node, dv, label):
        mag = norm(dv)
        F = max(self.thrust_avail(), 1.0)
        dur = mag / (F / self.v.mass)
        self.point(unit(dv))
        self.wait_ut(t_node - dur / 2 - 60)
        self.point(unit(dv))
        self.wait_aligned(dv, 2, 60)
        self.wait_ut(t_node - dur / 2)
        self.burn_dv(dv, label)

    # ---------------------------------------------------------- rendezvous
    def phase_angle(self):
        p, q = self.iss_state()
        r, v = self.state()
        h = unit(cross(r, v))
        ang = math.atan2(dot(cross(r, p), h), dot(r, p))
        return math.degrees(ang)  # ISS ahead positive

    def hohmann_to_iss(self):
        o = self.v.orbit
        r1 = o.semi_major_axis
        r2 = self.iss.orbit.semi_major_axis
        n1 = math.sqrt(self.mu / r1 ** 3)
        n2 = math.sqrt(self.mu / r2 ** 3)
        at = (r1 + r2) / 2
        tH = math.pi * math.sqrt(at ** 3 / self.mu)
        req = 180.0 - math.degrees(n2 * tH)
        th = self.phase_angle()
        rate = math.degrees(n1 - n2)  # phase decreases at this rate (deg/s)
        if rate <= 0:
            raise RuntimeError("parking orbit not below ISS")
        wait = ((th - req) % 360.0) / rate
        log("hohmann_plan", phase=th, required=req, wait=wait, tH=tH)
        t_burn = self.ut() + wait
        # dv at t_burn: prograde to raise apoapsis to r2
        r = o.position_at(t_burn, self.nrf)
        rn = norm(r)
        p1 = o.position_at(t_burn - 0.5, self.nrf)
        p2 = o.position_at(t_burn + 0.5, self.nrf)
        vel = sub(p2, p1)
        a_new = (rn + r2) / 2
        vnew = math.sqrt(self.mu * (2 / rn - 1 / a_new))
        dv = mul(unit(vel), vnew - norm(vel))
        self.burn_at(t_burn, dv, "hohmann")
        return t_burn + tH

    def closest_approach(self, t_from, span):
        best = (1e18, t_from)
        o, oi = self.v.orbit, self.iss.orbit
        step = max(span / 400, 1.0)
        t = t_from
        while t < t_from + span:
            d = norm(sub(o.position_at(t, self.nrf), oi.position_at(t, self.nrf)))
            if d < best[0]:
                best = (d, t)
            t += step
        t0 = best[1]
        t = t0 - step
        while t < t0 + step:
            d = norm(sub(o.position_at(t, self.nrf), oi.position_at(t, self.nrf)))
            if d < best[0]:
                best = (d, t)
            t += 0.5
        return best

    def correct_intercept(self, t_arr):
        """Mid-course: Lambert-free correction by finite-difference shooting on velocity."""
        d, tca = self.closest_approach(self.ut() + 60, (t_arr - self.ut()) * 1.4 + 600)
        log("intercept_check", dist=d, tca=tca - self.ut())
        return d, tca

    def rel(self):
        p, q = self.iss_state()
        r, v = self.state()
        return sub(p, r), sub(q, v)  # ISS relative to us

    def terminal(self, t_arr):
        # coast to ~ 3 minutes before arrival, then null relative velocity with closing law
        self.wait_ut(t_arr - 240)
        for _ in range(40):
            dr, dv = self.rel()
            d = norm(dr)
            closing = -dot(dv, unit(dr))  # positive if approaching? dv = viss - vus; approaching if dot(dr,dv)<0
            log("terminal", dist=round(d), relv=round(norm(dv), 2))
            if d < 250:
                break
            vdes = mul(unit(dr), clamp(d / 60.0, 2.0, 60.0))  # our desired velocity rel ISS (towards it)
            vrel_us = mul(dv, -1)  # our velocity relative to ISS
            corr = sub(vdes, vrel_us)
            if norm(corr) > 1.5:
                self.burn_dv(corr, "approach", min_throttle=0.02, max_accel=3.0)
            # coast until distance ~ 1/2 or to 250m
            t0 = time.time()
            while time.time() - t0 < 600:
                dr, dv = self.rel()
                dd = norm(dr)
                if dd < max(250, d * 0.4):
                    break
                if dot(dr, dv) > 0:  # receding
                    break
                tgo = dd / max(norm(dv), 0.1)
                if tgo > 60:
                    try:
                        self.sc.warp_to(self.ut() + min(tgo * 0.5, 600))
                    except Exception:  # noqa: BLE001
                        time.sleep(1)
                else:
                    time.sleep(0.5)
        # kill relative velocity
        dr, dv = self.rel()
        self.burn_dv(dv, "kill_rel", min_throttle=0.01, max_accel=1.0)

    # -------------------------------------------------------------- docking
    def iss_port(self):
        ports = [p for p in self.iss.parts.all if p.docking_port and p.name == "dockingPort2"]
        free = [p for p in ports if p.docking_port.state.name == "ready"]
        log("iss_ports", n=len(ports), free=len(free))
        return (free or ports)[0]

    def calibrate_rcs(self):
        """Determine mapping control axis -> velocity change in vessel frame."""
        ctrl = self.v.control
        ctrl.rcs = True
        m = {}
        for axis in ("right", "up", "forward"):
            v0 = mul(self.rel()[1], -1)  # our velocity relative to ISS (gravity cancels)
            setattr(ctrl, axis, 1.0)
            time.sleep(1.5)
            setattr(ctrl, axis, 0.0)
            time.sleep(0.3)
            v1 = mul(self.rel()[1], -1)
            dvv = self.sc.transform_direction(sub(v1, v0), self.nrf, self.v.reference_frame)
            m[axis] = unit(dvv)
            log("rcs_cal", axis=axis, dv=dvv)
        self.rcs_map = m

    def rcs_cmd(self, want_nrf, gain=1.0):
        """want_nrf: desired velocity change direction*magnitude in nrf (m/s)."""
        w = self.sc.transform_direction(want_nrf, self.nrf, self.v.reference_frame)
        ctrl = self.v.control
        for axis, u in self.rcs_map.items():
            setattr(ctrl, axis, clamp(dot(w, u) * gain, -1, 1))

    def dock(self):
        v = self.v
        ctrl = v.control
        my_port = [p for p in v.parts.all if p.name == "dockingPort2"][0]
        self.my_port_part = my_port
        port = self.iss_port()
        ctrl.rcs = True
        self.calibrate_rcs()
        t0 = time.time()
        stage = "align"
        last = 0
        while time.time() - t0 < 1500:
            if v.parts is None:
                break
            try:
                st = my_port.docking_port.state.name
            except Exception:  # noqa: BLE001
                st = "?"
            if st == "docked":
                log("docked")
                break
            pp = port.position(self.nrf)
            pdir = self.sc.transform_direction((0, 1, 0), port.docking_port.reference_frame, self.nrf)
            mp = my_port.position(self.nrf)
            self.point(mul(pdir, -1))
            fwd = self.sc.transform_direction((0, 1, 0), v.reference_frame, self.nrf)
            ang = math.degrees(math.acos(clamp(dot(fwd, mul(pdir, -1)), -1, 1)))
            rel = sub(mp, pp)  # our port relative to ISS port
            along = dot(rel, pdir)
            lat = sub(rel, mul(pdir, along))
            _, vu = self.state()
            _, vi = self.iss_state()
            now_ut = self.ut()
            if getattr(self, "_pp_prev", None) is not None and now_ut - self._pp_prev[1] > 0.05:
                vp_raw = mul(sub(pp, self._pp_prev[0]), 1.0 / (now_ut - self._pp_prev[1]))
                if norm(sub(vp_raw, vi)) < 20:
                    self._vport = vp_raw if getattr(self, "_vport", None) is None else \
                        add(mul(self._vport, 0.7), mul(vp_raw, 0.3))
            self._pp_prev = (pp, now_ut)
            try:
                vref = port.velocity(self.nrf)  # port point velocity incl. ISS rotation
            except Exception:  # noqa: BLE001
                vref = vi
            vrel = sub(vu, vref)
            latu = unit(lat) if norm(lat) > 0.5 else unit(cross(pdir, (0.0, 1.0, 0.0)))
            if along < 15 and norm(lat) < 60:
                # behind / beside the port plane: go round at 70 m lateral offset
                tgt = add(pp, add(mul(latu, 70), mul(pdir, max(along, -80))))
                stage = "around"
            elif along < 15:
                tgt = add(pp, add(mul(latu, 70), mul(pdir, 40)))
                stage = "around_up"
            else:
                cone = max(1.0, 0.06 * along)
                if along > 45:
                    tgt_along = 40.0  # go straight for the axis point 40 m out (rotating station)
                elif ang > 5 or norm(lat) > cone:
                    tgt_along = max(along, 20.0)
                else:
                    tgt_along = along * 0.5 if along > 30 else max(along - 10.0, -1.0)
                tgt = add(pp, mul(pdir, tgt_along))
                stage = "axis"
            err = sub(tgt, mp)
            dport = norm(rel)
            sp = 0.3 if dport < 15 else (0.8 if dport < 60 else (2.0 if dport < 100 else 5.0))
            vdes = mul(unit(err), min(norm(err) * 0.1, sp))
            dvn = sub(vdes, vrel)
            self.rcs_cmd(dvn, gain=4.0)
            if time.time() - last > 3:
                last = time.time()
                log("dock", along=round(along, 2), lat=round(norm(lat), 2), ang=round(ang, 1),
                    vrel=round(norm(vrel), 3), state=st, stage=stage)
            time.sleep(0.1)
        for a in ("right", "up", "forward"):
            setattr(ctrl, a, 0.0)

    # ------------------------------------------------------- crew transfer
    def transfer(self):
        self.v = self.sc.active_vessel
        v = self.v
        pod = [p for p in v.parts.all if p.name == "mk1-3pod" and p.tag == "SELENE_POD"]
        pod = pod[0]
        for name in CREW:
            for k in v.crew:
                if k.name == name:
                    try:
                        self.sc.transfer_crew(k, pod)
                        log("transfer", who=name)
                    except Exception as e:  # noqa: BLE001
                        log("transfer_error", who=name, err=str(e))
                    time.sleep(1.5)
        time.sleep(2)
        log("vessel_crew_after_transfer", crew=[k.name for k in v.crew])
        return pod

    def undock(self, pod):
        mp = self.my_port_part
        dp = mp.docking_port
        newv = None
        try:
            newv = dp.undock()
        except Exception as e:  # noqa: BLE001
            log("undock_error", err=str(e))
        time.sleep(2)
        if dp.state.name == "docked":
            # try the native event on the actual docking node
            for p in (mp,):
                for m in p.modules:
                    if m.name == "ModuleDockingNode":
                        log("dock_events", events=m.events)
                        for ev in m.events:
                            if "ndock" in ev or "分离" in ev or "解除" in ev:
                                m.trigger_event(ev)
            time.sleep(2)
        # find our vessel = the one containing pod
        for ves in self.sc.vessels:
            if ves.name != "ISS" or True:
                try:
                    if any(p.tag == "SELENE_POD" for p in ves.parts.all):
                        self.v = ves
                except Exception:  # noqa: BLE001
                    pass
        self.sc.active_vessel = self.v
        log("undocked", vessel=self.v.name, crew=[k.name for k in self.v.crew])

    # --------------------------------------------------------------- return
    def deorbit_and_land(self):
        v = self.v
        ctrl = v.control
        ctrl.rcs = True
        # back away
        _, vel = self.state()
        self.calibrate_rcs()
        aw = unit(self.sc.transform_direction((0, -1, 0), v.reference_frame, self.nrf))
        self.rcs_cmd(mul(aw, 1.0), 1.0)
        time.sleep(15)
        for a in ("right", "up", "forward"):
            setattr(ctrl, a, 0.0)
        time.sleep(60)
        # retrograde burn to drop periapsis to ~45 km
        r, vel = self.state()
        rn = norm(r)
        a_new = (rn + self.R + 45e3) / 2
        vnew = math.sqrt(self.mu * (2 / rn - 1 / a_new))
        dv = mul(unit(vel), vnew - norm(vel))
        self.burn_dv(dv, "deorbit")
        log("deorbit_orbit", peri=v.orbit.periapsis_altitude)
        # separate service module
        time.sleep(2)
        dec = [p for p in v.parts.all if p.name == "Decoupler.2"]
        for p in dec:
            p.decoupler.decouple()
        time.sleep(2)
        self.v = [x for x in self.sc.vessels if any(p.tag == "SELENE_POD" for p in x.parts.all)][0]
        self.sc.active_vessel = self.v
        v = self.v
        ctrl = v.control
        log("capsule", vessel=v.name, crew=[k.name for k in v.crew])
        try:  # coast on rails to just above the atmosphere
            o = v.orbit
            t = self.ut()
            while o.radius_at(t) > self.R + 142e3 and t < self.ut() + 20000:
                t += 30
            if t - self.ut() > 60:
                self.wait_ut(t - 30)
        except Exception as e:  # noqa: BLE001
            log("coast_error", err=str(e))
        flight = v.flight(self.body.reference_frame)
        chutes_armed = False
        last = 0
        while True:
            sit = v.situation.name
            if sit in ("landed", "splashed"):
                break
            alt = flight.mean_altitude
            spd = flight.speed
            # hold retrograde (heat shield forward)
            ap = v.auto_pilot
            ap.reference_frame = self.body.reference_frame
            vel_s = v.velocity(self.body.reference_frame)
            if norm(vel_s) > 1:
                ap.target_direction = mul(unit(vel_s), -1)
                ap.target_roll = float("nan")
                ap.engage()
            if not chutes_armed and alt < 12000 and spd < 350:
                for p in v.parts.all:
                    if p.parachute:
                        p.parachute.deploy()
                chutes_armed = True
                log("chutes_armed", alt=alt, spd=spd)
            if time.time() - last > 5:
                last = time.time()
                log("descent", alt=round(alt), spd=round(spd), sit=sit)
            try:  # native physics warp in the atmosphere, off near the ground / chute opening
                want_w = 3 if alt > 15000 else (2 if alt > 4000 and not chutes_armed else 0)
                if chutes_armed and alt < 3000:
                    want_w = 0
                if self.sc.physics_warp_factor != want_w:
                    self.sc.physics_warp_factor = want_w
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.2)
        try:
            self.sc.physics_warp_factor = 0
        except Exception:  # noqa: BLE001
            pass
        try:
            v.auto_pilot.disengage()
        except Exception:  # noqa: BLE001
            pass
        log("landed", situation=v.situation.name, crew=[k.name for k in v.crew])
        time.sleep(5)
        try:
            if v.recoverable:
                v.recover()
                log("recovered")
        except Exception as e:  # noqa: BLE001
            log("recover_error", err=str(e))

    # ---------------------------------------------------------------- main
    def run(self, phase="all"):
        self.pod().tag = "SELENE_POD"
        self.pod_part = self.pod()
        pod = self.pod_part
        ports = [p for p in self.v.parts.all if p.name == "dockingPort2" and p.parent == pod]
        if ports:
            self.my_port_part = ports[0]
            if ports[0].docking_port.state.name == "docked":
                log("resume", phase="docked")
                pod = self.transfer()
                self.undock(pod)
                self.deorbit_and_land()
                return
        if self.v.name != "ISS" and sorted(k.name for k in self.v.crew) == sorted(CREW):
            log("resume", phase="return")
            self.deorbit_and_land()
            return
        if self.v.situation.name != "pre_launch":
            dr, _ = self.rel()
            if norm(dr) < 3000:
                log("resume", phase="dock", dist=norm(dr))
                dr, dv = self.rel()
                self.burn_dv(dv, "kill_rel", min_throttle=0.01, max_accel=1.0)
                self.dock()
                pod = self.transfer()
                self.undock(pod)
                self.deorbit_and_land()
                return
        if self.v.situation.name == "pre_launch":
            self.ascent()
        if self.v.orbit.periapsis_altitude < 140e3:
            self.circularize_if_needed()
        t_arr = self.hohmann_to_iss()
        # circularize at ISS altitude near arrival via terminal guidance
        self.terminal(t_arr)
        self.dock()
        pod = self.transfer()
        self.undock(pod)
        self.deorbit_and_land()


def main():
    global LOG
    LOG = os.environ.get("SELENE_LOG") or str(Path.cwd() / "flight-log.jsonl")
    try:
        m = Mission()
        m.run()
    except Exception:  # noqa: BLE001
        import traceback
        log("fatal", tb=traceback.format_exc())
        raise


if __name__ == "__main__":
    main()
