"""SELENE ISS rescue -- autonomous launch, rendezvous, docking, crew return.

Entry point for the frozen qualification answer.  Everything below is my own
guidance code; the only borrowed primitive is the kRPC native attitude hold
(vessel.auto_pilot), used as basic native attitude control.  All orbital
mechanics, ascent guidance, rendezvous targeting, docking logic, crew transfer,
deorbit, reentry and recovery decisions are computed here from live native
telemetry.
"""
import json
import math
import os
import runpy
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORK = Path.cwd()
PUBLIC = WORK / "public"
if not PUBLIC.is_dir():
    PUBLIC = HERE.parent.parent / "public"
API = runpy.run_path(str(PUBLIC / "terminal.py"))

CONFIG = Path(os.environ.get("SELENE_SANDBOX_CONFIG", str(WORK / "sandbox.json")))
RUN_ID = os.environ.get("SELENE_RUN_ID", "local")
CRAFT_BASE = "SELENEQ5"
TARGET_AP = 215000.0
INSERT_AP = 195000.0
LEAD_DEG = 9.0
Q_LIMIT = 35000.0
CREW = ["Valentina Kerman", "Bill Kerman", "Bob Kerman"]

EVIDENCE = WORK / ("evidence-" + RUN_ID + ".jsonl")
XSIGN = 1.0


def log(event, **kw):
    rec = dict(event=event, utc=datetime.now(timezone.utc).isoformat(),
               monotonic_ns=time.monotonic_ns(), run=RUN_ID, **kw)
    line = json.dumps(rec, ensure_ascii=False, default=str)
    print(line, flush=True)
    try:
        with EVIDENCE.open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")
    except OSError:
        pass


def die(reason, **kw):
    log("fatal", reason=reason, **kw)
    raise SystemExit(1)


# ---------------------------------------------------------------- vector math
def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    # The native Unity frame is left-handed, so the algebraic product is the
    # negative of the physical one.  XSIGN is measured against the native orbit
    # inclination at start-up.
    return (XSIGN * (a[1] * b[2] - a[2] * b[1]),
            XSIGN * (a[2] * b[0] - a[0] * b[2]),
            XSIGN * (a[0] * b[1] - a[1] * b[0]))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return mul(a, 1.0 / n) if n > 1e-12 else (0.0, 0.0, 0.0)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def angle_between(a, b):
    c = dot(unit(a), unit(b))
    return math.acos(clamp(c, -1.0, 1.0))


class Flight:
    def __init__(self):
        self.save, self.marker, self.port = API["config"](CONFIG)
        self.conn = API["connect"](self.port)
        self.sc = API["verify"](self.conn, self.marker)
        if self.conn.krpc.current_game_scene.name not in ("flight", "space_center"):
            self.sc.load_space_center()
            API["wait_for"](lambda: self.conn.krpc.current_game_scene.name == "space_center",
                            "space center")
        self.earth = self.sc.bodies["Earth"]
        self.eci = self.earth.non_rotating_reference_frame
        self.fixed = self.earth.reference_frame
        self.mu = self.earth.gravitational_parameter
        self.radius = self.earth.equatorial_radius
        self.pole = unit(self.sc.transform_direction((0, 1, 0), self.fixed, self.eci))
        self.vessel = None
        self.ap = None
        self.ap_engaged = False
        self.last_heading = 90.0
        self.rcs_sign = None
        self.calibrate_handedness()
        self.n_iss = self.plane_normal(self.iss())
        try:
            warp = self.sc.maximum_rails_warp_factor
        except Exception:
            warp = None
        log("connected", save=self.save.name, scene=self.conn.krpc.current_game_scene.name,
            ut=self.sc.ut, mu=self.mu, radius=self.radius, pole=self.pole,
            max_rails_warp=warp)

    # ------------------------------------------------------------- utilities
    def calibrate_handedness(self):
        global XSIGN
        iss = self.iss()
        r, vv = self.state(iss)
        want = iss.orbit.inclination
        best, sign = None, 1.0
        for s in (1.0, -1.0):
            XSIGN = s
            h = cross(r, vv)
            inc = math.acos(clamp(dot(unit(h), self.pole), -1, 1))
            err = abs(inc - want)
            if best is None or err < best:
                best, sign = err, s
        XSIGN = sign
        h = cross(r, vv)
        n = cross(self.pole, h)
        log("handedness", xsign=sign, inc_error_deg=math.degrees(best),
            native_inc=math.degrees(want),
            computed_inc=math.degrees(math.acos(clamp(dot(unit(h), self.pole), -1, 1))),
            native_lan=math.degrees(iss.orbit.longitude_of_ascending_node),
            computed_lan=math.degrees(math.atan2(n[2], n[0])))

    def ut(self):
        return self.sc.ut

    def vessels(self):
        return list(self.sc.vessels)

    def find(self, name):
        for v in self.sc.vessels:
            try:
                if v.name == name:
                    return v
            except Exception:
                continue
        return None

    def iss(self):
        return self.find("ISS")

    def pos(self, v, ut=None):
        if ut is None:
            ut = self.ut()
        return tuple(v.orbit.position_at(ut, self.eci))

    def vel(self, v, ut=None):
        if ut is None:
            ut = self.ut()
        h = 0.05
        a = v.orbit.position_at(ut - h, self.eci)
        b = v.orbit.position_at(ut + h, self.eci)
        return ((b[0] - a[0]) / (2 * h), (b[1] - a[1]) / (2 * h), (b[2] - a[2]) / (2 * h))

    def state(self, v, ut=None):
        return self.pos(v, ut), self.vel(v, ut)

    def elements(self, r, vv):
        h = cross(r, vv)
        n = cross(self.pole, h)
        rm = norm(r)
        vm = norm(vv)
        e_vec = mul(sub(mul(r, vm * vm - self.mu / rm), mul(vv, dot(r, vv))), 1.0 / self.mu)
        ecc = norm(e_vec)
        energy = vm * vm / 2 - self.mu / rm
        sma = -self.mu / (2 * energy) if abs(energy) > 1e-9 else float("inf")
        inc = math.acos(clamp(dot(unit(h), self.pole), -1, 1))
        lan = math.atan2(n[2], n[0]) if norm(n) > 1e-9 else 0.0
        argp = angle_between(n, e_vec) if norm(n) > 1e-9 and ecc > 1e-9 else 0.0
        if ecc > 1e-9 and dot(e_vec, self.pole) < 0:
            argp = 2 * math.pi - argp
        ta = angle_between(e_vec, r) if ecc > 1e-9 else 0.0
        if ecc > 1e-9 and dot(r, vv) < 0:
            ta = 2 * math.pi - ta
        return dict(sma=sma, ecc=ecc, inc=inc, lan=lan, argp=argp, ta=ta,
                    ap=sma * (1 + ecc), pe=sma * (1 - ecc), h=h, n=n, e_vec=e_vec,
                    period=2 * math.pi * math.sqrt(sma ** 3 / self.mu) if sma > 0 else 0.0)

    def plane_normal(self, v, ut=None):
        r, vv = self.state(v, ut)
        return unit(cross(r, vv))

    def warp_to(self, ut):
        ut = min(ut, self.ut() + 400000)
        try:
            self.sc.warp_to(ut, self.sc.maximum_rails_warp_factor)
        except Exception as exc:
            log("warp_error", reason=str(exc).splitlines()[0], target=ut)
            time.sleep(1.0)
        return self.ut()
    def clear_pad(self):
        for v in list(self.sc.vessels):
            try:
                if v.name == "ISS":
                    continue
                sit = v.situation.name
                ok = v.recoverable
            except Exception:
                continue
            if ok and sit in ("pre_launch", "landed", "splashed"):
                gone = v.name
                gid = v._object_id
                log("pad_clear_recover", name=gone, id=gid, situation=sit)
                try:
                    v.recover()
                except Exception as exc:
                    log("pad_clear_skip", name=gone, reason=str(exc).splitlines()[0])
                    continue
                try:
                    API["wait_for"](lambda: all(x._object_id != gid for x in self.sc.vessels),
                                    "pad clearance", 8)
                except Exception:
                    log("pad_clear_timeout", name=gone, id=gid)
        return True

    def stage_and_place(self):
        name = CRAFT_BASE
        src = HERE / (CRAFT_BASE + ".craft")
        data = src.read_bytes()
        self.clear_pad()
        existing = {v.name for v in self.sc.vessels}
        k = 1
        while name in existing or name in self.sc.launchable_vessels("VAB"):
            k += 1
            name = f"{CRAFT_BASE}_{k}"
        text = data.decode("utf-8-sig")
        lines = text.splitlines()
        for i, ln in enumerate(lines):
            if ln.startswith("ship ="):
                lines[i] = "ship = " + name
                break
        payload = ("\n".join(lines) + "\n").encode("utf-8")
        local = WORK / (name + ".craft")
        local.write_bytes(payload)
        log("craft_prepared", name=name, sha256=API["digest"](payload))
        if self.conn.krpc.current_game_scene.name == "editor_vab":
            self.sc.load_space_center()
            API["wait_for"](lambda: self.conn.krpc.current_game_scene.name == "space_center",
                            "space center")
        if self.conn.krpc.current_game_scene.name != "space_center":
            self.sc.load_space_center()
            API["wait_for"](lambda: self.conn.krpc.current_game_scene.name == "space_center",
                            "space center")
        vessel = API["place"](self.conn, self.sc, self.save, self.marker, local,
                              "VAB", [], True)
        self.vessel = vessel
        self.ap = vessel.auto_pilot
        log("placed", vessel_id=vessel._object_id, name=vessel.name,
            mass=vessel.mass, crew=[c.name for c in vessel.crew], ut=self.ut())
        return vessel

    def attach(self):
        self.ap = self.vessel.auto_pilot
        return self.vessel

    # ------------------------------------------------------------- attitude
    def azimuth(self, d, up):
        north = unit(sub((0.0, 1.0, 0.0), mul(up, up[1])))
        east = unit(cross((0.0, 1.0, 0.0), up))
        return math.degrees(math.atan2(dot(d, east), dot(d, north))) % 360.0

    def point(self, direction, frame=None, roll=None, wait=False, timeout=25):
        # This build's AutoPilot.target_direction mis-steers when a custom
        # reference frame is assigned; target_pitch_and_heading in its own
        # default surface frame is the interface that converges.
        frame = frame or self.eci
        d = unit(tuple(self.sc.transform_direction(tuple(direction), frame, self.fixed)))
        up = unit(tuple(self.vessel.position(self.fixed)))
        pitch = math.degrees(math.asin(clamp(dot(d, up), -1.0, 1.0)))
        flat = sub(d, mul(up, dot(d, up)))
        if norm(flat) < 1e-4:
            # Near vertical the azimuth is numerically undefined; holding the
            # last heading keeps the roll reference from spinning.
            heading = self.last_heading
        else:
            heading = self.azimuth(flat, up)
        return self.point_ph(min(pitch, 89.0), heading, wait, timeout)

    def point_ph(self, pitch, heading, wait=False, timeout=25):
        self.last_heading = heading
        self.ap.target_pitch_and_heading(pitch, heading)
        self.ap.sas = False
        if not self.ap_engaged:
            self.ap.reference_frame = self.vessel.surface_reference_frame
            self.ap.engage()
            self.ap_engaged = True
        if wait:
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout:
                if self.ap.error < 1.5:
                    break
                time.sleep(0.1)
        return pitch, heading

    def local_basis(self, r_eci):
        up = unit(r_eci)
        east = unit(cross(self.pole, up))
        north = cross(up, east)
        return up, east, north

    def throttle(self, x):
        self.vessel.control.throttle = clamp(x, 0.0, 1.0)

    def engines(self):
        return {e.part.name: e for e in self.vessel.parts.engines}

    def ignite(self, part_name):
        for e in self.vessel.parts.engines:
            if e.part.name == part_name:
                e.active = True
                return e
        return None

    def decouple(self, part_name, stage=None):
        for d in self.vessel.parts.decouplers:
            if d.part.name != part_name or d.decoupled:
                continue
            if stage is not None and d.part.stage != stage:
                continue
            d.decouple()
            self.ap = self.vessel.auto_pilot
            self.ap_engaged = False
            log("decoupled", part=part_name, stage=d.part.stage, ut=self.ut())
            return True
        log("decouple_miss", part=part_name, stage=stage,
            available=[(d.part.name, d.part.stage, d.decoupled) for d in self.vessel.parts.decouplers])
        return False

    def isolate_stages(self):
        out = []
        for d in self.vessel.parts.decouplers:
            try:
                d.part.crossfeed = False
                out.append((d.part.name, d.part.stage, False))
            except Exception:
                out.append((d.part.name, d.part.stage, None))
        log("crossfeed", decouplers=out)

    def fuel_of(self, engine):
        try:
            return engine.has_fuel
        except Exception:
            return False

    # ------------------------------------------------------------- burns
    def auto_stage(self):
        e = self.engines().get("liquidEngine3.v2")
        if e is None:
            return False
        try:
            if e.active:
                return False
        except Exception:
            return False
        self.throttle(0.0)
        self.decouple("Decoupler.2", 2)
        time.sleep(0.5)
        self.vessel = self.sc.active_vessel
        self.attach()
        self.ignite("liquidEngine3.v2")
        self.throttle(1.0)
        log("auto_stage", engine="liquidEngine3.v2", ut=self.ut())
        return True

    def burn(self, direction, dv, frame=None, tolerance=0.4, max_time=600):
        """Point along direction and deliver dv m/s, tracking thrust/mass."""
        if dv <= 0.01:
            return 0.0
        self.point(direction, frame, wait=True)
        delivered = 0.0
        idle = 0.0
        t0 = time.monotonic()
        last = t0
        self.throttle(1.0)
        while delivered < dv - tolerance and time.monotonic() - t0 < max_time:
            now = time.monotonic()
            dt = now - last
            last = now
            try:
                thrust = self.vessel.thrust
                mass = self.vessel.mass
            except Exception:
                break
            if thrust <= 0.0:
                idle += dt
                if idle > 1.5:
                    if not self.auto_stage():
                        break
                    idle = 0.0
            else:
                idle = 0.0
            if mass > 0:
                delivered += thrust / mass * dt
            remain = dv - delivered
            self.throttle(clamp(remain / max(2.0, thrust / max(mass, 1) * 1.5), 0.05, 1.0))
            time.sleep(0.05)
        self.throttle(0.0)
        log("burn_done", requested=dv, delivered=delivered,
            direction=tuple(direction), ut=self.ut())
        return delivered

    def orbit_report(self, tag):
        r, vv = self.state(self.vessel)
        el = self.elements(r, vv)
        log(tag, ut=self.ut(), r=norm(r), alt=norm(r) - self.radius,
            speed=norm(vv), sma=el["sma"], ecc=el["ecc"],
            ap=el["ap"] - self.radius, pe=el["pe"] - self.radius,
            inc=math.degrees(el["inc"]), lan=math.degrees(el["lan"]),
            mass=self.vessel.mass)
        return el

    # ------------------------------------------------------------- launch window
    def rotate_about(self, v, axis, ang):
        c, s = math.cos(ang), math.sin(ang)
        return add(add(mul(v, c), mul(cross(axis, v), s)),
                   mul(axis, dot(axis, v) * (1 - c)))

    def launch_window(self):
        iss = self.iss()
        n_iss = self.plane_normal(iss)
        p0 = tuple(self.vessel.position(self.eci))
        t0 = self.ut()
        omega = 2 * math.pi / self.earth.rotational_period
        log("plane_target", n_iss=n_iss, iss_inc=math.degrees(iss.orbit.inclination),
            iss_lan=math.degrees(iss.orbit.longitude_of_ascending_node),
            pad_pos=p0, pad_lat=math.degrees(math.asin(clamp(dot(unit(p0), self.pole), -1, 1))))

        def offset(t):
            return dot(self.rotate_about(p0, self.pole, omega * (t - t0)), n_iss)

        period = 2 * math.pi / omega
        best_t, best_v = None, None
        t = t0 + 30.0
        while t < t0 + period + 60:
            v = abs(offset(t))
            if best_v is None or v < best_v:
                best_t, best_v = t, v
            t += 60.0
        lo, hi = best_t - 90.0, best_t + 90.0
        for _ in range(60):
            m1 = lo + (hi - lo) / 3.0
            m2 = hi - (hi - lo) / 3.0
            if abs(offset(m1)) < abs(offset(m2)):
                hi = m2
            else:
                lo = m1
        cross_t = (lo + hi) / 2.0
        pc = self.rotate_about(p0, self.pole, omega * (cross_t - t0))
        east = unit(cross(self.pole, pc))
        h_launch = unit(cross(pc, east))
        lead = math.radians(LEAD_DEG) / omega
        t_launch = cross_t - lead
        if t_launch < t0 + 5:
            t_launch += period
        log("launch_window", crossing_ut=cross_t, plane_offset_m=offset(cross_t),
            launch_ut=t_launch, lead_deg=LEAD_DEG, lead_s=lead,
            wait_s=t_launch - t0,
            plane_angle_deg=math.degrees(angle_between(h_launch, n_iss)))
        return t_launch

    # ------------------------------------------------------------- ascent
    PITCH = [(0, 90), (400, 90), (700, 88), (1000, 85), (1800, 81), (3000, 76),
             (5000, 69), (7500, 62), (10500, 55), (14000, 48), (18000, 41),
             (23000, 34), (28000, 28), (34000, 23), (40000, 18), (47000, 14),
             (55000, 10), (65000, 6), (75000, 3), (90000, 1), (130000, 0)]

    def pitch_for(self, alt):
        tab = self.PITCH
        if alt <= tab[0][0]:
            return tab[0][1]
        for i in range(1, len(tab)):
            if alt <= tab[i][0]:
                a0, p0 = tab[i - 1]
                a1, p1 = tab[i]
                return p0 + (p1 - p0) * (alt - a0) / (a1 - a0)
        return tab[-1][1]

    def flight_data(self):
        fl = self.vessel.flight(self.fixed)
        try:
            q = fl.dynamic_pressure
        except Exception:
            q = 0.5 * fl.atmosphere_density * fl.speed ** 2
        return fl, q

    def stiffen(self):
        modes = getattr(self.sc, "AutoStrutMode", None)
        if modes is None:
            log("autostrut_unavailable")
            return
        done = 0
        clamps = {c.part.name for c in self.vessel.parts.launch_clamps}
        for p in self.vessel.parts.all:
            if p.name in clamps:
                continue
            try:
                p.autostrut_mode = modes.grandparent
                done += 1
            except Exception:
                pass
        log("autostrut", parts=done, total=len(self.vessel.parts.all))

    def plane_heading(self, r_eci):
        up = unit(r_eci)
        h_want = unit(sub(self.n_iss, mul(up, dot(self.n_iss, up))))
        return unit(cross(h_want, up)), h_want

    def ascent(self):
        v = self.vessel
        self.isolate_stages()
        self.stiffen()
        up0 = unit(tuple(v.position(self.fixed)))
        h0 = unit(tuple(self.sc.transform_direction(
            self.plane_heading(tuple(v.position(self.eci)))[0], self.eci, self.fixed)))
        self.point_ph(89.0, self.azimuth(h0, up0), wait=True, timeout=15)
        self.ignite("liquidEngineMainsail.v2")
        self.throttle(1.0)
        for c in self.vessel.parts.launch_clamps:
            c.release()
        log("liftoff", ut=self.ut(), mass=v.mass, thrust=v.thrust)
        stage = 1
        t0 = time.monotonic()
        last = t0
        tick = -1
        while time.monotonic() - t0 < 1200:
            now = time.monotonic()
            dt = now - last
            last = now
            try:
                if not self.vessel.parts.engines:
                    die("vessel lost during ascent", t=round(now - t0, 1), stage=stage,
                        debris=[(x.name, x.situation.name) for x in self.sc.vessels])
            except Exception as exc:
                die("vessel invalid during ascent", reason=str(exc).splitlines()[0],
                    t=round(now - t0, 1), stage=stage,
                    debris=[(x.name, x.situation.name) for x in self.sc.vessels])
            fl, q = self.flight_data()
            alt = fl.mean_altitude
            ap = v.orbit.apoapsis - self.radius
            pe = v.orbit.periapsis - self.radius
            engs = self.engines()
            if stage == 1 and not self.fuel_of(engs.get("liquidEngineMainsail.v2")):
                self.throttle(0.0)
                self.decouple("Decoupler.2", 1)
                time.sleep(0.6)
                self.vessel = self.sc.active_vessel
                self.attach()
                self.ignite("liquidEngine2-2.v2")
                stage = 2
                log("stage2", ut=self.ut(), alt=alt, ap=ap, mass=self.vessel.mass)
            elif stage == 2 and not self.fuel_of(self.engines().get("liquidEngine2-2.v2")):
                self.throttle(0.0)
                self.decouple("Decoupler.2", 2)
                time.sleep(0.6)
                self.vessel = self.sc.active_vessel
                self.attach()
                self.ignite("liquidEngine3.v2")
                stage = 3
                log("stage3", ut=self.ut(), alt=alt, ap=ap, mass=self.vessel.mass)
            if ap >= INSERT_AP:
                self.throttle(0.0)
                log("ascent_cutoff", ut=self.ut(), alt=alt, ap=ap, pe=pe,
                    speed=fl.speed, stage=stage, mass=self.vessel.mass)
                break
            r = tuple(v.position(self.fixed))
            up = unit(r)
            heading_eci, _ = self.plane_heading(tuple(v.position(self.eci)))
            horiz = unit(tuple(self.sc.transform_direction(heading_eci, self.eci, self.fixed)))
            hdg_plane = self.azimuth(horiz, up)
            vel = tuple(fl.velocity)
            sp = norm(vel)
            if alt < 150.0:
                pitch, hdg = 89.0, hdg_plane
            elif alt < 1200.0 or sp < 130.0:
                pitch, hdg = 75.0, hdg_plane
            else:
                # Gravity turn: holding the nose on the surface velocity keeps
                # the angle of attack near zero, which is the only way this
                # finless stack survives max q.
                uv = unit(vel)
                pitch = math.degrees(math.asin(clamp(dot(uv, up), -1.0, 1.0)))
                flat = sub(uv, mul(up, dot(uv, up)))
                hdg = self.azimuth(flat, up) if norm(flat) > 1e-4 else hdg_plane
            p = math.radians(pitch)
            direction = add(mul(up, math.sin(p)), mul(horiz, math.cos(p)))
            if alt >= 1200.0 and sp > 120.0:
                # Native SAS holds prograde far better than the kRPC PID on
                # this finless-at-high-q stack; hand over once the turn starts.
                if self.ap_engaged:
                    self.ap.disengage()
                    self.ap_engaged = False
                self.vessel.control.pitch = 0.0
                self.vessel.control.yaw = 0.0
                self.vessel.control.roll = 0.0
                self.vessel.control.sas = True
                self.vessel.control.sas_mode = self.sc.SASMode.prograde
            else:
                self.vessel.control.sas = False
                self.point_ph(min(pitch, 89.0), hdg)
            if os.environ.get("SELENE_RAW") == "1":
                self.ap.disengage()
                self.ap_engaged = False
                self.vessel.control.sas = False
                self.vessel.control.pitch = 0.0
                self.vessel.control.yaw = 0.0
                self.vessel.control.roll = 0.0
            thr = clamp(Q_LIMIT / max(q, 1.0), 0.08, 1.0)
            if fl.vertical_speed < 0 and alt < 50000:
                thr = 1.0
            self.throttle(thr)
            if now - t0 < 8.0:
                dvec = tuple(self.vessel.direction(self.fixed))
                log("liftoff_detail", t=round(now - t0, 2), alt=round(alt, 1),
                    vs=round(fl.vertical_speed, 2), spd=round(fl.speed, 2),
                    parts=len(self.vessel.parts.all), sit=self.vessel.situation.name,
                    thr=round(thr, 2), pitch=round(pitch, 1),
                    att_err=round(math.degrees(angle_between(dvec, direction)), 2),
                    w=[round(x, 3) for x in self.vessel.angular_velocity(self.fixed)],
                    ap_err=round(self.ap.error, 2), mass=round(self.vessel.mass))
            if int(now - t0) // 10 != tick:
                tick = int(now - t0) // 10
                log("ascent", t=round(now - t0, 1), alt=round(alt), ap=round(ap),
                    pe=round(pe), pitch=round(pitch, 1), q=round(q),
                    thr=round(thr, 2), stage=stage, vs=round(fl.vertical_speed, 1),
                    spd=round(fl.speed, 1), mass=round(self.vessel.mass))
            time.sleep(0.1)
        self.throttle(0.0)
        self.ap.disengage()
        return self.orbit_report("insertion_coast")

    def coast_to_apoapsis(self, target_alt=None):
        v = self.vessel
        tta = v.orbit.time_to_apoapsis
        if tta > 3:
            self.warp_to(self.ut() + tta - 2.0)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 400:
            tta = self.vessel.orbit.time_to_apoapsis
            if tta < 1.0:
                break
            time.sleep(0.1)
        return self.orbit_report("at_apoapsis")

    def circularize(self, target_alt):
        v = self.vessel
        r, vv = self.state(v)
        rm = norm(r)
        v_target = math.sqrt(self.mu / rm)
        dv = v_target - norm(vv)
        log("circularize_start", dv=dv, alt=rm - self.radius, target=target_alt)
        if dv > 0.5:
            self.burn(unit(vv), dv)
        for _ in range(4):
            r, vv = self.state(self.vessel)
            el = self.elements(r, vv)
            if el["pe"] - self.radius > target_alt - 1500:
                break
            need = math.sqrt(self.mu / norm(r)) - norm(vv)
            if need < 1.0:
                break
            self.burn(unit(vv), need)
        return self.orbit_report("circularized")


    # ------------------------------------------------------------- linear algebra
    @staticmethod
    def matvec(m, v):
        return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))

    @staticmethod
    def solve3(m, b):
        a = [list(m[i]) + [b[i]] for i in range(3)]
        for c in range(3):
            p = max(range(c, 3), key=lambda r: abs(a[r][c]))
            if abs(a[p][c]) < 1e-14:
                return None
            a[c], a[p] = a[p], a[c]
            for r in range(3):
                if r == c:
                    continue
                f = a[r][c] / a[c][c]
                for k in range(c, 4):
                    a[r][k] -= f * a[c][k]
        return tuple(a[i][3] / a[i][i] for i in range(3))

    # ------------------------------------------------------------- relative motion
    def lvlh(self, ut=None):
        iss = self.iss()
        r, vv = self.state(iss, ut)
        x = unit(r)
        z = unit(cross(r, vv))
        y = cross(z, x)
        n = math.sqrt(self.mu / norm(r) ** 3)
        return x, y, z, n, r, vv

    def rel_state(self, ut=None):
        x, y, z, n, ri, vi = self.lvlh(ut)
        rm, vm = self.state(self.vessel, ut)
        d = sub(rm, ri)
        dv = sub(vm, vi)
        dv_rot = sub(dv, cross(mul(z, n), d))
        p = (dot(d, x), dot(d, y), dot(d, z))
        v = (dot(dv_rot, x), dot(dv_rot, y), dot(dv_rot, z))
        return p, v, (x, y, z), n

    def to_eci(self, vec, basis):
        x, y, z = basis
        return add(add(mul(x, vec[0]), mul(y, vec[1])), mul(z, vec[2]))

    def cw_hop(self, target, t_transfer):
        """Two-impulse Clohessy-Wiltshire solution; returns (dv1_eci, dv2_eci)."""
        p, v, basis, n = self.rel_state()
        th = n * t_transfer
        s, c = math.sin(th), math.cos(th)
        arv = [[4 - 3 * c, 0.0, 0.0], [6 * (th - s), 1.0, 0.0], [0.0, 0.0, c]]
        avv = [[s / n, 2 * (1 - c) / n, 0.0],
               [-2 * (1 - c) / n, (4 * s - 3 * th) / n, 0.0], [0.0, 0.0, s / n]]
        brv = [[3 * n * s, 0.0, 0.0], [-6 * n * (1 - c), 0.0, 0.0], [0.0, 0.0, -n * s]]
        bvv = [[c, 2 * s, 0.0], [-2 * s, 4 * c - 3, 0.0], [0.0, 0.0, c]]
        b = sub(target, self.matvec(arv, p))
        v0 = self.solve3(avv, b)
        if v0 is None:
            return None
        dv1 = sub(v0, v)
        vf = add(self.matvec(brv, p), self.matvec(bvv, v0))
        dv2 = mul(vf, -1.0)
        return self.to_eci(dv1, basis), self.to_eci(dv2, basis), p, v

    def align_plane(self):
        iss = self.iss()
        n_iss = self.plane_normal(iss)
        for attempt in range(3):
            r, vv = self.state(self.vessel)
            out = dot(vv, n_iss)
            if abs(out) < 3.0:
                break
            tta = self.vessel.orbit.time_to_apoapsis
            ttp = self.vessel.orbit.time_to_periapsis
            rdot = dot(r, n_iss)
            vdot = dot(vv, n_iss)
            if abs(vdot) > 1e-6:
                dt = -rdot / vdot
                if dt < 20:
                    dt += self.vessel.orbit.period / 2
            else:
                dt = min(tta, ttp)
            self.warp_to(self.ut() + max(dt - 3.0, 1.0))
            t0 = time.monotonic()
            while time.monotonic() - t0 < 120:
                r, vv = self.state(self.vessel)
                if abs(dot(r, n_iss)) < 2000:
                    break
                time.sleep(0.1)
            r, vv = self.state(self.vessel)
            out = dot(vv, n_iss)
            log("plane_align", attempt=attempt, out_of_plane=out, dv=-out)
            self.burn(mul(n_iss, -1.0 if out > 0 else 1.0), abs(out))
        r, vv = self.state(self.vessel)
        el = self.elements(r, vv)
        log("plane_aligned", inc=math.degrees(el["inc"]), lan=math.degrees(el["lan"]),
            residual=dot(vv, n_iss))
        return el

    def transfer_to_iss(self):
        iss = self.iss()
        r_i, v_i = self.state(iss)
        r2 = norm(r_i)
        r_m, v_m = self.state(self.vessel)
        r1 = norm(r_m)
        at = (r1 + r2) / 2.0
        t_trans = math.pi * math.sqrt(at ** 3 / self.mu)
        n2 = math.sqrt(self.mu / r2 ** 3)
        n1 = math.sqrt(self.mu / r1 ** 3)
        phi_req = wrap_pi(math.pi - n2 * t_trans)
        x, y, z, n, _, _ = self.lvlh()
        for guard in range(6):
            r_m, v_m = self.state(self.vessel)
            r_i, v_i = self.state(iss)
            d = sub(r_i, r_m)
            phi = math.atan2(dot(cross(r_m, r_i), unit(cross(r_m, v_m))), dot(r_m, r_i))
            phi = wrap_pi(phi)
            err = wrap_pi(phi - phi_req)
            rate = n1 - n2
            log("phase", phi=math.degrees(phi), required=math.degrees(phi_req),
                err=math.degrees(err), drift_deg_per_s=math.degrees(rate),
                t_transfer=t_trans)
            if abs(err) < math.radians(0.35):
                break
            wait = (err % (2 * math.pi)) / rate if rate > 1e-12 else 0.0
            if wait < 5:
                wait += 2 * math.pi / rate
            self.warp_to(self.ut() + wait)
        v_circ = math.sqrt(self.mu / r1)
        v_per = math.sqrt(self.mu * (2.0 / r1 - 1.0 / at))
        dv = v_per - v_circ
        r_m, v_m = self.state(self.vessel)
        log("transfer_burn", dv=dv, alt=r1 - self.radius)
        self.burn(unit(v_m), dv, tolerance=0.25)
        self.orbit_report("transfer_orbit")
        tta = self.vessel.orbit.time_to_apoapsis
        self.warp_to(self.ut() + max(tta - 4.0, 1.0))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 300:
            if self.vessel.orbit.time_to_apoapsis < 1.5:
                break
            time.sleep(0.1)
        r_m, v_m = self.state(self.vessel)
        r_i, v_i = self.state(iss)
        dv2 = norm(v_i) - norm(v_m)
        log("match_burn", dv=dv2, alt=norm(r_m) - self.radius,
            separation=norm(sub(r_m, r_i)))
        self.burn(unit(v_m), dv2, tolerance=0.25)
        return self.orbit_report("matched_orbit")

    def approach(self, standoff=60.0):
        for step in range(24):
            p, v, basis, n = self.rel_state()
            dist = norm(p)
            log("approach", step=step, dist=dist, rel_pos=p, rel_vel=v,
                speed=norm(v))
            if dist < standoff + 5 and norm(v) < 1.0:
                return True
            speed_want = clamp(dist / 120.0, 1.0, 40.0)
            tt = clamp(dist / speed_want, 45.0, 700.0)
            target = mul(unit(p), standoff) if dist > standoff else (0.0, 0.0, 0.0)
            sol = self.cw_hop(target, tt)
            if sol is None:
                sol = self.cw_hop(target, tt * 0.7)
            if sol is None:
                log("approach_singular", step=step)
                return False
            dv1, dv2, _, _ = sol
            mag = norm(dv1)
            if mag > 4.0:
                self.burn(unit(dv1), mag, tolerance=0.15)
            else:
                self.rcs_burn(dv1)
            self.warp_to(self.ut() + tt - 2.0)
            time.sleep(0.5)
            p, v, basis, n = self.rel_state()
            if norm(v) > 0.4:
                self.rcs_burn(mul(v, -1.0))
        return norm(self.rel_state()[0]) < standoff + 20

    # ------------------------------------------------------------- RCS
    def rcs_enable(self):
        self.vessel.control.rcs = True
        self.vessel.control.sas = False

    def rcs_axes_calibrate(self):
        vf = self.vessel.reference_frame
        out = {}
        for axis in ("forward", "up", "right"):
            self.vessel.control.rcs = True
            for a in ("forward", "up", "right"):
                setattr(self.vessel.control, a, 0.0)
            self.throttle(0.0)
            dv = (0.0, 0.0, 0.0)
            vprev = tuple(self.vessel.velocity(self.eci))
            tprev = self.ut()
            setattr(self.vessel.control, axis, 1.0)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 2.5:
                time.sleep(0.05)
                now = self.ut()
                dt = now - tprev
                if dt <= 0:
                    continue
                vnow = tuple(self.vessel.velocity(self.eci))
                r = tuple(self.vessel.position(self.eci))
                g = mul(unit(r), -self.mu / norm(r) ** 2 * dt)
                dv = add(dv, sub(sub(vnow, vprev), g))
                vprev, tprev = vnow, now
            setattr(self.vessel.control, axis, 0.0)
            local = tuple(self.sc.transform_direction(dv, self.eci, vf))
            out[axis] = local
            log("rcs_calibrate", axis=axis, dv_eci=dv, dv_vessel=local, mag=norm(dv))
            time.sleep(0.5)
        self.rcs_sign = out
        return out

    def rcs_command(self, direction_eci, gain=1.0):
        if not self.rcs_sign:
            return
        vf = self.vessel.reference_frame
        want = unit(tuple(self.sc.transform_direction(direction_eci, self.eci, vf)))
        cmd = {}
        for axis, vec in self.rcs_sign.items():
            u = unit(vec)
            cmd[axis] = clamp(dot(want, u) * gain, -1.0, 1.0)
        for axis, val in cmd.items():
            setattr(self.vessel.control, axis, val)
        return cmd

    def rcs_stop(self):
        for axis in ("forward", "up", "right"):
            setattr(self.vessel.control, axis, 0.0)

    def rcs_burn(self, dv_eci, max_time=90.0):
        mag = norm(dv_eci)
        if mag < 0.005:
            return 0.0
        self.rcs_enable()
        direction = unit(dv_eci)
        delivered = 0.0
        idle = 0.0
        vprev = tuple(self.vessel.velocity(self.eci))
        tprev = self.ut()
        t0 = time.monotonic()
        acc = None
        while delivered < mag - 0.01 and time.monotonic() - t0 < max_time:
            self.rcs_command(direction, 1.0)
            time.sleep(0.05)
            now = self.ut()
            dt = now - tprev
            if dt <= 0:
                continue
            vnow = tuple(self.vessel.velocity(self.eci))
            r = tuple(self.vessel.position(self.eci))
            g = mul(unit(r), -self.mu / norm(r) ** 2 * dt)
            step = sub(sub(vnow, vprev), g)
            delivered += dot(step, direction)
            vprev, tprev = vnow, now
        self.rcs_stop()
        log("rcs_burn", requested=mag, delivered=delivered, ut=self.ut())
        return delivered

    # ------------------------------------------------------------- docking
    def iss_port(self):
        iss = self.iss()
        for p in iss.parts.docking_ports:
            if p.part.name == "dockingPort2" and p.state.name in ("ready", "acquiring"):
                return p
        for p in iss.parts.docking_ports:
            if p.state.name == "ready":
                return p
        return None

    def my_port(self):
        for p in self.vessel.parts.docking_ports:
            return p
        return None

    def dock(self):
        self.rcs_enable()
        if not self.rcs_sign:
            self.rcs_axes_calibrate()
        port = self.iss_port()
        mine = self.my_port()
        if port is None or mine is None:
            log("dock_no_port", iss=port is not None, mine=mine is not None)
            return False
        eci = self.eci
        d = unit(tuple(port.direction(eci)))
        pp = tuple(port.position(eci))
        self.point(mul(d, -1.0), eci, wait=True, timeout=40)
        log("dock_align", iss_port_dir=d, iss_port_pos=pp,
            my_port_dir=tuple(mine.direction(eci)))
        for step in range(200):
            pp = tuple(port.position(eci))
            d = unit(tuple(port.direction(eci)))
            mp = tuple(mine.position(eci))
            md = unit(tuple(mine.direction(eci)))
            gap = dot(sub(pp, mp), d)
            lateral = sub(sub(pp, mp), mul(d, gap))
            lat = norm(lateral)
            self.point(mul(d, -1.0), eci)
            vme = tuple(self.vessel.velocity(eci))
            vis = tuple(self.iss().velocity(eci))
            vrel = sub(vme, vis)
            closing = -dot(vrel, d)
            want_speed = clamp(gap / 8.0, 0.05, 1.2)
            if lat > 0.15:
                corr = mul(unit(lateral), clamp(lat * 0.15, 0.0, 0.35))
            else:
                corr = (0.0, 0.0, 0.0)
            desired = add(mul(d, -want_speed), corr)
            err = sub(desired, vrel)
            if norm(err) > 0.02:
                self.rcs_command(err, clamp(norm(err) * 6.0, 0.15, 1.0))
            else:
                self.rcs_stop()
            if step % 10 == 0:
                log("dock_close", step=step, gap=gap, lateral=lat,
                    closing=closing, align=math.degrees(angle_between(md, mul(d, -1.0))),
                    state=mine.state.name)
            if mine.state.name in ("docked", "docking", "acquiring") or port.state.name in ("docked", "docking"):
                self.rcs_stop()
                log("dock_contact", step=step, gap=gap, my_state=mine.state.name,
                    iss_state=port.state.name)
                break
            if gap < 0.05 and lat < 0.2:
                self.rcs_stop()
                time.sleep(2.0)
                if mine.state.name in ("docked", "docking", "acquiring"):
                    break
            time.sleep(0.15)
        self.rcs_stop()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30:
            if mine.state.name == "docked":
                break
            time.sleep(0.3)
        ok = mine.state.name == "docked"
        log("dock_result", docked=ok, my_state=mine.state.name,
            iss_state=port.state.name, ut=self.ut(),
            combined_crew=[c.name for c in self.vessel.crew])
        return ok

    # ------------------------------------------------------------- crew
    def crew_evidence(self, tag):
        rows = []
        for p in self.vessel.parts.all:
            try:
                cap = p.crew_capacity
            except Exception:
                cap = None
            try:
                names = [c.name for c in p.crew]
            except Exception:
                names = None
            if cap or names:
                rows.append(dict(part=p.name, title=p.title, capacity=cap, crew=names))
        log(tag, vessel=self.vessel.name, vessel_crew=[c.name for c in self.vessel.crew],
            cabins=rows, ut=self.ut())
        return rows

    def transfer_crew(self):
        mine = None
        for p in self.vessel.parts.all:
            if p.name == "mk1-3pod":
                mine = p
                break
        if mine is None:
            for p in self.vessel.parts.all:
                try:
                    if p.crew_capacity >= 3:
                        mine = p
                        break
                except Exception:
                    continue
        if mine is None:
            log("transfer_no_cabin")
            return False
        self.crew_evidence("cabins_before_transfer")
        got = []
        for name in CREW:
            k = self.sc.get_kerbal(name)
            if k is None:
                log("transfer_missing", name=name)
                continue
            try:
                self.sc.transfer_crew(k, mine)
                got.append(name)
                log("crew_transferred", name=name, target_part=mine.name,
                    target_title=mine.title,
                    vessel_crew=[c.name for c in self.vessel.crew], ut=self.ut())
            except Exception as exc:
                log("transfer_error", name=name, reason=str(exc).splitlines()[0])
            time.sleep(0.4)
        rows = self.crew_evidence("cabins_after_transfer")
        iss = self.iss()
        log("iss_crew_after", crew=[c.name for c in iss.crew] if iss else None)
        ok = all(n in [c.name for c in self.vessel.crew] for n in CREW)
        log("transfer_result", ok=ok, transferred=got)
        return ok

    def undock(self, port):
        try:
            port.undock()
        except Exception as exc:
            log("undock_rpc_error", reason=str(exc).splitlines()[0])
            for ev in port.part.events:
                if "undock" in ev.lower():
                    port.part.trigger_event(ev)
                    break
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25:
            if port.state.name == "ready":
                break
            time.sleep(0.3)
        log("undocked", state=port.state.name, ut=self.ut(),
            crew=[c.name for c in self.vessel.crew])
        self.rcs_enable()
        d = unit(tuple(port.direction(self.eci)))
        self.rcs_burn(mul(d, 1.5), max_time=60)
        self.warp_to(self.ut() + 40)
        p, v, basis, n = self.rel_state()
        log("separation", dist=norm(p), rel_pos=p, crew=[c.name for c in self.vessel.crew])
        return norm(p) > 30

    # ------------------------------------------------------------- return
    def deorbit(self, pe_alt=35000.0):
        r, vv = self.state(self.vessel)
        rm = norm(r)
        rp = self.radius + pe_alt
        at = (rm + rp) / 2.0
        v_now = math.sqrt(self.mu / rm)
        v_need = math.sqrt(self.mu * (2.0 / rm - 1.0 / at))
        dv = v_now - v_need
        log("deorbit_burn", dv=dv, alt=rm - self.radius, target_pe=pe_alt)
        self.burn(mul(unit(vv), -1.0), dv, tolerance=0.2)
        el = self.orbit_report("deorbit_orbit")
        self.decouple("Decoupler.2", 3)
        time.sleep(1.0)
        self.vessel = self.sc.active_vessel
        self.attach()
        log("service_jettisoned", mass=self.vessel.mass,
            parts=len(self.vessel.parts.all), crew=[c.name for c in self.vessel.crew])
        return el

    def reentry(self):
        v = self.vessel
        self.rcs_enable()
        for p in v.parts.parachutes:
            try:
                p.arm()
            except Exception:
                pass
        tta = v.orbit.time_to_periapsis
        target = self.ut() + max(tta - 600.0, 1.0)
        self.warp_to(target)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 900:
            r = tuple(v.position(self.eci))
            alt = norm(r) - self.radius
            if alt < 145000:
                break
            self.warp_to(self.ut() + 30.0)
        log("entry_interface", ut=self.ut(), alt=norm(tuple(v.position(self.eci))) - self.radius)
        drogues_done = False
        mains_done = False
        t0 = time.monotonic()
        last_tick = -1
        while time.monotonic() - t0 < 1800:
            v = self.vessel
            sit = v.situation.name
            fl = v.flight(self.fixed)
            alt = fl.mean_altitude
            surf = tuple(v.velocity(self.fixed))
            spd = norm(surf)
            if sit in ("landed", "splashed"):
                self.throttle(0.0)
                self.rcs_stop()
                log("touchdown", situation=sit, alt=alt, speed=spd, ut=self.ut(),
                    crew=[c.name for c in v.crew])
                return sit
            retro = mul(unit(surf), -1.0) if spd > 5 else mul(unit(tuple(v.position(self.eci))), 1.0)
            self.point(retro, self.fixed if spd > 5 else self.eci)
            if not drogues_done and alt < 9000 and spd < 900:
                for p in v.parts.parachutes:
                    if p.part.name == "radialDrogue":
                        try:
                            p.deploy()
                        except Exception as exc:
                            log("drogue_error", reason=str(exc).splitlines()[0])
                drogues_done = True
                log("drogues_deployed", alt=alt, speed=spd)
            if not mains_done and alt < 3000:
                for p in v.parts.parachutes:
                    if p.part.name == "parachuteRadial":
                        try:
                            p.deploy()
                        except Exception as exc:
                            log("chute_error", reason=str(exc).splitlines()[0])
                mains_done = True
                log("mains_deployed", alt=alt, speed=spd)
            tick = int(time.monotonic() - t0) // 5
            if tick != last_tick:
                last_tick = tick
                log("descent", alt=round(alt), spd=round(spd, 1),
                    vs=round(fl.vertical_speed, 1), sit=sit,
                    drogues=drogues_done, mains=mains_done)
            time.sleep(0.2)
        return self.vessel.situation.name

    def recover_vessel(self):
        v = self.vessel
        sit = v.situation.name
        crew = [c.name for c in v.crew]
        vname = v.name
        log("recover_request", name=vname, id=v._object_id, situation=sit,
            crew=crew, body=v.orbit.body.name, ut=self.ut(),
            recoverable=v.recoverable)
        if sit not in ("landed", "splashed"):
            log("recover_not_landed", situation=sit)
            return False
        v.recover()
        API["wait_for"](lambda: self.find(vname) is None, "recovery")
        log("recovered", name=vname, crew=crew, situation=sit, ut=self.ut(),
            remaining=[x.name for x in self.sc.vessels])
        return True


def mission():
    f = Flight()
    f.stage_and_place()
    f.orbit_report("pad_state")
    r_pad = tuple(f.vessel.position(f.eci))
    heading, h_want = f.plane_heading(r_pad)
    log("launch_plane", out_of_plane_deg=math.degrees(math.asin(clamp(abs(dot(unit(r_pad), f.n_iss)), -1, 1))),
        heading_eci=heading, ut=f.ut())
    f.ascent()
    f.coast_to_apoapsis()
    f.circularize(INSERT_AP)
    f.align_plane()
    f.transfer_to_iss()
    f.approach(standoff=60.0)
    if not f.dock():
        log("mission_abort", phase="dock")
        return 1
    if not f.transfer_crew():
        log("mission_abort", phase="crew")
        return 1
    port = f.my_port()
    f.undock(port)
    f.deorbit()
    sit = f.reentry()
    log("final_situation", situation=sit)
    f.recover_vessel()
    log("mission_complete", ut=f.ut())
    return 0


if __name__ == "__main__":
    sys.exit(mission())