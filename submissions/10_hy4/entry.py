"""SELENE ISS rescue: autonomous native flight controller (formal entry v2).

Uses only the issued kRPC 0.5.4 client, live native telemetry and basic native
attitude hold. All guidance, staging, rendezvous, docking, crew transfer and
reentry logic is implemented here. No ready-made autopilot, no orbit editing,
no reloads and no crewed hand-flying.
"""
import json
import math
import os
import socket
import sys
import time
import traceback
from pathlib import Path

NAMES = ("Valentina Kerman", "Bill Kerman", "Bob Kerman")


def connect():
    cfg = Path(os.environ.get("SELENE_SANDBOX_CONFIG", ""))
    workspace = cfg.parent if cfg.is_file() else Path.cwd()
    port = 50000
    if cfg.is_file():
        port = int(json.loads(cfg.read_text(encoding="utf-8-sig")).get("port", 50000))
    archive = workspace / "public" / "dependencies" / "krpc-python-0.5.4.zip"
    sys.path.insert(0, str(archive) + "/krpc-0.5.4")
    import krpc
    socket.setdefaulttimeout(20)
    return krpc.connect(name="SELENE-HY4-01-rescue", address="127.0.0.1",
                        rpc_port=port, stream_port=None, use_pregenerated_stubs=True)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return scale(a, 1.0 / n) if n > 1e-12 else (0.0, 0.0, 1.0)


def dist(a, b):
    return norm(sub(a, b))


def solve3(columns, target):
    m = [[columns[j][i] for j in range(3)] + [target[i]] for i in range(3)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return (0.0, 0.0, 0.0)
        m[c], m[p] = m[p], m[c]
        pv = m[c][c]
        m[c] = [x / pv for x in m[c]]
        for r in range(3):
            if r != c and abs(m[r][c]) > 1e-15:
                f = m[r][c]
                m[r] = [m[r][k] - f * m[c][k] for k in range(4)]
    return (m[0][3], m[1][3], m[2][3])


RATES = (1, 5, 10, 50, 100, 1000, 10000, 100000)


class Mission:
    def __init__(self):
        self.conn = connect()
        try:
            self.conn.krpc.paused = False
        except Exception:
            pass
        self.sc = self.conn.space_center
        self.earth = self.sc.bodies["Earth"]
        self.NR = self.earth.non_rotating_reference_frame
        self.mu = self.earth.gravitational_parameter
        self.R = self.earth.equatorial_radius
        self.wv = self.earth.angular_velocity(self.NR)
        self.w = norm(self.wv)
        self.wh = unit(self.wv)
        self.phase = "init"
        self.t0 = time.monotonic()
        self.v = self.ap = self.ctl = None
        self.refresh()

    def log(self, event, **fields):
        print(json.dumps({"event": event, "phase": self.phase, "ut": round(self.sc.ut, 2),
                          "wall": round(time.monotonic() - self.t0, 1), **fields},
                         ensure_ascii=False, default=str), flush=True)

    def refresh(self):
        self.v = self.sc.active_vessel
        self.ap = self.v.auto_pilot
        self.ctl = self.v.control
        try:
            self.ap.reference_frame = self.NR
        except Exception as exc:
            self.log("aim_frame_failed", reason=str(exc))
        try:
            self.ap.engage()
        except Exception:
            pass
        return self.v

    def aim(self, direction):
        self.ap.target_direction = tuple(unit(direction))

    def iss(self):
        for v in self.sc.vessels:
            if v.name == "ISS":
                return v
        raise RuntimeError("ISS vessel not found")

    def iss_pos(self, ut=None):
        ut = self.sc.ut if ut is None else ut
        return self.iss().orbit.position_at(ut, self.NR)

    def iss_vel(self, ut=None):
        ut = self.sc.ut if ut is None else ut
        o = self.iss().orbit
        return sub(o.position_at(ut + 1.0, self.NR), o.position_at(ut, self.NR))

    def iss_normal(self):
        ut = self.sc.ut
        o = self.iss().orbit
        return unit(cross(o.position_at(ut, self.NR),
                          sub(o.position_at(ut + 2.0, self.NR), o.position_at(ut, self.NR))))

    def relative_velocity(self):
        return sub(self.v.velocity(self.NR), self.iss_vel())

    def engines(self):
        return [(e.part.name, bool(e.active), bool(e.has_fuel)) for e in self.v.parts.engines]

    def ensure_engine(self):
        """Rails warp can leave engines shut down; restore them natively."""
        if any(e.active for e in self.v.parts.engines):
            return
        for e in self.v.parts.engines:
            for mod in e.part.modules:
                if mod.name.startswith("ModuleEngines"):
                    for action in ("ActivateAction", "OnAction"):
                        try:
                            mod.set_action(action, True)
                        except Exception:
                            pass
        time.sleep(0.3)
        self.log("ensure_engine", engines=self.engines())

    def warp_until(self, target_ut, limit=240.0):
        """Use the native warp-to call, which stops exactly at the game UT."""
        if target_ut <= self.sc.ut:
            return
        before = self.sc.ut
        try:
            self.sc.physics_warp_factor = 0
            self.sc.warp_to(target_ut, max_rails_rate=100000.0, max_physics_rate=4.0)
        except Exception as exc:
            self.log("warp_to_failed", reason=str(exc), before=round(before),
                     target=round(target_ut), ut=round(self.sc.ut))
        try:
            self.sc.rails_warp_factor = 0
            self.sc.physics_warp_factor = 0
        except Exception:
            pass
        time.sleep(0.3)
        self.refresh()
        self.ensure_engine()
        self.log("warp_done", target=round(target_ut, 1), ut=round(self.sc.ut, 1),
                 overshoot=round(self.sc.ut - target_ut, 2), engines=self.engines())

    def launch_window(self):
        n = self.iss_normal()
        r0v = self.v.position(self.NR)
        r0 = unit(r0v)
        delta = math.asin(max(-1.0, min(1.0, dot(n, r0))))
        c = scale(self.wh, dot(r0v, self.wh))
        u = sub(r0v, c)
        wu = cross(self.wh, u)
        A, B, C = dot(n, u), dot(n, wu), -dot(n, c)
        R = math.hypot(A, B)
        window = None
        if R > 0 and abs(C / R) <= 1.000001:
            ratio = max(-1.0, min(1.0, C / R))
            base = math.atan2(B, A)
            window = min((base + s * math.acos(ratio)) % (2 * math.pi) / self.w + self.sc.ut
                         for s in (1, -1))
        e = unit(cross(n, r0))
        east = unit(cross(self.wv, r0))
        if dot(e, east) < 0:
            e = scale(e, -1.0)
        self.log("launch_window", delta_deg=round(math.degrees(delta), 5),
                 window_ut=window, in_plane=[round(x, 5) for x in e])
        return delta, window, e

    # ---------------------------------------------------------------- ascent
    PITCH_TABLE = ((0, 90), (500, 86), (2000, 70), (5000, 50), (10000, 32),
                   (20000, 18), (35000, 10), (55000, 4), (80000, 1))

    def pitch_for(self, alt):
        t = self.PITCH_TABLE
        if alt <= t[0][0]:
            return t[0][1]
        for (a0, p0), (a1, p1) in zip(t, t[1:]):
            if a0 <= alt <= a1:
                return p0 + (p1 - p0) * (alt - a0) / (a1 - a0)
        return 1.0

    def ascent(self, park_ap, in_plane):
        self.phase = "ascent"
        if not any(e.active for e in self.v.parts.engines):
            self.ctl.activate_next_stage()
            time.sleep(0.3)
            self.refresh()
        self.log("ignition", stage=self.ctl.current_stage, engines=self.engines())
        self.ctl.throttle = 1.0
        started = time.monotonic()
        staged = False
        last_log = started
        while time.monotonic() - started < 900:
            try:
                f = self.v.flight(self.earth.reference_frame)
                alt = f.mean_altitude
                apo = self.v.orbit.apoapsis_altitude
                per = self.v.orbit.periapsis_altitude
                rhat = unit(self.v.position(self.NR))
                e = unit(sub(in_plane, scale(rhat, dot(in_plane, rhat))))
                if alt < 45000:
                    pitch = self.pitch_for(alt)
                    q = f.dynamic_pressure
                    throttle = max(0.90, min(1.0, 1.0 - max(0.0, q - 50000.0) / 250000.0))
                else:
                    target_vs = max(0.0, min(600.0, (park_ap - alt) / 150.0))
                    pitch = max(-12.0, min(20.0, (target_vs - f.vertical_speed) / 10.0))
                    throttle = max(0.0, min(1.0, (park_ap - apo) / 35000.0))
                rad = math.radians(pitch)
                self.aim(add(scale(rhat, math.sin(rad)), scale(e, math.cos(rad))))
                self.ctl.throttle = throttle
                if (not staged and time.monotonic() - started > 8 and alt > 2000
                        and self.ctl.current_stage > 2
                        and not any(x.active and x.has_fuel for x in self.v.parts.engines)):
                    self.log("stage_separation", stage=self.ctl.current_stage, alt=round(alt))
                    self.ctl.throttle = 0.0
                    self.ctl.activate_next_stage()
                    time.sleep(0.5)
                    self.refresh()
                    self.ctl.throttle = 1.0
                    staged = True
                    self.log("stage_done", stage=self.ctl.current_stage, engines=self.engines())
                if apo >= park_ap - 3000:
                    break
                if time.monotonic() - last_log > 20:
                    last_log = time.monotonic()
                    self.log("ascent", alt=round(alt), apo=round(apo), per=round(per),
                             vs=round(f.vertical_speed), spd=round(f.speed),
                             pitch=round(pitch, 1), stage=self.ctl.current_stage,
                             engines=self.engines())
            except Exception as exc:
                self.log("ascent_step_error", reason=str(exc))
            time.sleep(0.10)
        self.ctl.throttle = 0.0
        self.log("orbit", alt=round(self.altitude()),
                 apo=round(self.v.orbit.apoapsis_altitude),
                 per=round(self.v.orbit.periapsis_altitude),
                 sma=round(self.v.orbit.semi_major_axis),
                 inc=round(math.degrees(self.v.orbit.inclination), 3),
                 stage=self.ctl.current_stage, mass=round(self.v.mass),
                 engines=self.engines())
        self.ensure_engine()

    def coast_and_circularize(self, park_ap):
        """Coast to apoapsis with native physics warp, then burn to circular speed."""
        self.phase = "coast"
        started = time.monotonic()
        last_log = started
        while time.monotonic() - started < 300:
            try:
                tta = self.v.orbit.time_to_apoapsis
                self.aim(unit(self.v.velocity(self.NR)))
                if tta < 8:
                    break
                try:
                    self.sc.physics_warp_factor = 3 if tta > 25 else 0
                except Exception:
                    pass
                if time.monotonic() - last_log > 15:
                    last_log = time.monotonic()
                    self.log("coast", tta=round(tta), alt=round(self.altitude()))
            except Exception as exc:
                self.log("coast_step_error", reason=str(exc))
            time.sleep(0.08)
        try:
            self.sc.physics_warp_factor = 0
        except Exception:
            pass
        self.refresh()
        self.log("coast_end", tta=round(self.v.orbit.time_to_apoapsis),
                 alt=round(self.altitude()), per=round(self.v.orbit.periapsis_altitude))
        self.ensure_engine()
        self.ctl.throttle = 0.12
        started = time.monotonic()
        while time.monotonic() - started < 240:
            try:
                r = norm(self.v.position(self.NR))
                v_target = math.sqrt(self.mu / r)
                self.aim(unit(self.v.velocity(self.NR)))
                if norm(self.v.velocity(self.NR)) >= v_target - 8:
                    break
            except Exception as exc:
                self.log("circ_step_error", reason=str(exc))
            time.sleep(0.06)
        self.ctl.throttle = 0.0
        self.log("orbit_circularized", apo=round(self.v.orbit.apoapsis_altitude),
                 per=round(self.v.orbit.periapsis_altitude),
                 ecc=round(self.v.orbit.eccentricity, 4),
                 inc=round(math.degrees(self.v.orbit.inclination), 3),
                 engines=self.engines())

    def altitude(self):
        return self.v.flight(self.earth.reference_frame).mean_altitude

    # ------------------------------------------------------------- rendezvous
    def phase_angle(self, ut):
        a = unit(self.v.orbit.position_at(ut, self.NR))
        b = unit(self.iss().orbit.position_at(ut, self.NR))
        n = self.iss_normal()
        return math.atan2(dot(cross(a, b), n), dot(a, b))

    def burn_delta_v(self, dv, direction, throttle=0.30, timeout=200):
        d = unit(direction)
        v0 = self.v.velocity(self.NR)
        goal = add(v0, scale(d, dv))
        self.aim(d)
        self.ctl.throttle = throttle
        started = time.monotonic()
        while time.monotonic() - started < timeout:
            try:
                self.aim(d)
                if dot(sub(goal, self.v.velocity(self.NR)), d) <= 0.15:
                    break
            except Exception as exc:
                self.log("burn_step_error", reason=str(exc))
            time.sleep(0.05)
        self.ctl.throttle = 0.0
        return dot(sub(self.v.velocity(self.NR), v0), d)

    def transfer_to_iss(self):
        """Coplanar Hohmann to the ISS orbit, with phase feedback after warping."""
        self.phase = "transfer"
        iss = self.iss()
        a_i = iss.orbit.semi_major_axis
        n_i = 2 * math.pi / iss.orbit.period
        a_p = self.v.orbit.semi_major_axis
        if a_p >= a_i - 2000:
            self.log("transfer_skipped", reason="orbit already at or above ISS SMA",
                     a_p=round(a_p), a_i=round(a_i))
            return
        a_t = (a_i + a_p) / 2.0
        t_f = math.pi * math.sqrt(a_t ** 3 / self.mu)
        n_p = 2 * math.pi / self.v.orbit.period
        dv1 = math.sqrt(self.mu / a_p) * (math.sqrt(2 * a_i / (a_p + a_i)) - 1.0)
        phi_req = (math.pi - n_i * t_f) % (2 * math.pi)
        for attempt in range(6):
            phi0 = self.phase_angle(self.sc.ut) % (2 * math.pi)
            err = ((phi0 - phi_req + math.pi) % (2 * math.pi)) - math.pi
            wait = (err % (2 * math.pi)) / max(1e-12, n_p - n_i)
            self.log("transfer_plan", attempt=attempt, a_p=round(a_p), a_i=round(a_i),
                     t_f=round(t_f), dv1=round(dv1, 2),
                     phi_req_deg=round(math.degrees(phi_req), 3),
                     phi0_deg=round(math.degrees(phi0), 3),
                     err_deg=round(math.degrees(err), 4), wait_s=round(wait))
            # A small phase residual (either side of the window) is a sub-km
            # miss; burning now is far better than waiting a whole synodic period.
            if abs(err) < math.radians(0.30) or wait <= 3:
                break
            self.warp_until(self.sc.ut + min(wait, 900000.0), limit=240)
            a_p = self.v.orbit.semi_major_axis
            n_p = 2 * math.pi / self.v.orbit.period
        self.ensure_engine()
        got = self.burn_delta_v(dv1, unit(self.v.velocity(self.NR)), throttle=0.10)
        self.log("transfer_burn", planned=round(dv1, 2), achieved=round(got, 2),
                 apo_alt=round(self.v.orbit.apoapsis_altitude))
        for attempt in range(6):
            tta = self.v.orbit.time_to_apoapsis
            if tta <= 12:
                break
            self.warp_until(self.sc.ut + tta - 8, limit=240)
            self.aim(unit(self.v.velocity(self.NR)))
        self.ensure_engine()
        self.ctl.throttle = 0.10
        started = time.monotonic()
        while time.monotonic() - started < 240:
            try:
                r = norm(self.v.position(self.NR))
                v_target = math.sqrt(self.mu / r)
                self.aim(unit(self.v.velocity(self.NR)))
                if norm(self.v.velocity(self.NR)) >= v_target - 8:
                    break
            except Exception as exc:
                self.log("circ_step_error", reason=str(exc))
            time.sleep(0.06)
        self.ctl.throttle = 0.0
        self.log("transfer_circularized", per_alt=round(self.v.orbit.periapsis_altitude),
                 apo_alt=round(self.v.orbit.apoapsis_altitude),
                 distance=round(dist(self.v.position(self.NR), self.iss_pos())))

    def prepare_rendezvous_orbit(self):
        """Ensure our orbit crosses the ISS orbit; native closest-approach
        prediction then supplies the exact intercept time."""
        self.phase = "prepare"
        iss = self.iss()
        target_alt = iss.orbit.semi_major_axis - self.R
        for attempt in range(4):
            apo = self.v.orbit.apoapsis_altitude
            per = self.v.orbit.periapsis_altitude
            self.log("prepare_orbit", attempt=attempt, apo=round(apo), per=round(per),
                     target=round(target_alt), mass=round(self.v.mass))
            if per > 145000 and per <= target_alt - 3000 and apo >= target_alt + 3000:
                return
            self.ensure_engine()
            mode = None
            if per < 145000 or per > target_alt - 3000:
                tta = self.v.orbit.time_to_apoapsis
                if tta > 30:
                    self.warp_until(self.sc.ut + tta - 10)
                mode = "raise_peri" if per < 145000 else "lower_peri"
            else:
                ttp = self.v.orbit.time_to_periapsis
                if ttp > 30:
                    self.warp_until(self.sc.ut + ttp - 10)
                mode = "raise_apo"
            retro = mode == "lower_peri"
            self.ctl.throttle = 0.08
            started = time.monotonic()
            while time.monotonic() - started < 150:
                try:
                    pro = unit(self.v.velocity(self.NR))
                    self.aim(scale(pro, -1.0) if retro else pro)
                    if mode == "raise_peri":
                        if self.v.orbit.periapsis_altitude >= target_alt - 6000:
                            break
                    elif mode == "lower_peri":
                        if self.v.orbit.periapsis_altitude <= target_alt - 3000:
                            break
                    elif self.v.orbit.apoapsis_altitude >= target_alt + 3000:
                        break
                except Exception as exc:
                    self.log("prep_step_error", reason=str(exc))
                time.sleep(0.06)
            self.ctl.throttle = 0.0

    def match_velocity(self, throttle=0.12):
        """Iteratively null the velocity relative to the ISS. Using the relative
        velocity (not inertial velocity) cancels the common gravity term."""
        self.phase = "coarse"
        self.ensure_engine()
        for attempt in range(6):
            vr = self.relative_velocity()
            mag = norm(vr)
            self.log("velocity_match", attempt=attempt, residual=round(mag, 3))
            if mag < 0.5:
                break
            d = unit(scale(vr, -1.0))
            self.aim(d)
            self.ctl.throttle = throttle
            started = time.monotonic()
            while time.monotonic() - started < 60:
                try:
                    self.aim(d)
                    if dot(self.relative_velocity(), d) >= -0.5:
                        break
                except Exception as exc:
                    self.log("match_step_error", reason=str(exc))
                time.sleep(0.05)
            self.ctl.throttle = 0.0
        self.ctl.throttle = 0.0
        self.log("velocity_matched", residual=round(norm(self.relative_velocity()), 3))

    def null_relative_velocity(self, max_dv=150.0):
        vr = self.relative_velocity()
        mag = norm(vr)
        if mag < 0.25:
            return 0.0
        self.ensure_engine()
        got = self.burn_delta_v(min(mag, max_dv), scale(vr, -1.0), throttle=0.25)
        self.log("relative_velocity_nulled", before=round(mag, 2), applied=round(got, 2))
        return got

    def coarse_rendezvous(self, want=2000.0):
        self.phase = "coarse"
        for attempt in range(8):
            d = dist(self.v.position(self.NR), self.iss_pos())
            self.log("coarse_check", attempt=attempt, distance=round(d))
            if d < want:
                return True
            try:
                times, dists = self.v.orbit.list_closest_approaches(self.iss().orbit, 80)
            except Exception as exc:
                self.log("closest_approach_failed", reason=str(exc))
                break
            if not times:
                break
            best = min(range(len(dists)), key=lambda i: dists[i])
            best_ut, best_d = times[best], dists[best]
            self.log("closest_approach", ut=round(best_ut), distance=round(best_d))
            if best_ut > self.sc.ut + 3:
                self.warp_until(best_ut - 2, limit=240)
            self.match_velocity()
            d2 = dist(self.v.position(self.NR), self.iss_pos())
            self.log("coarse_after", attempt=attempt, distance=round(d2))
            if d2 < want:
                return True
        d = dist(self.v.position(self.NR), self.iss_pos())
        self.log("coarse_end", distance=round(d))
        return d < 9000

    # ---------------------------------------------------------------- docking
    def rcs_columns(self, hold=0.55):
        cols = []
        for axis in ("forward", "up", "right"):
            before = self.relative_velocity()
            setattr(self.ctl, axis, 1.0)
            time.sleep(hold)
            setattr(self.ctl, axis, 0.0)
            after = self.relative_velocity()
            cols.append(sub(after, before))
            time.sleep(0.15)
        self.log("rcs_calibration", columns=[[round(x, 5) for x in c] for c in cols])
        return cols, hold

    def find_ports(self):
        our, their = None, None
        try:
            for p in self.v.parts.docking_ports:
                if p.part.name == "dockingPort2":
                    our = p
                    break
        except Exception:
            pass
        try:
            iports = list(self.iss().parts.docking_ports)
            for p in iports:
                if p.part.name == "dockingPort2" and "ready" in str(p.state).lower():
                    their = p
                    break
            if their is None:
                their = next((p for p in iports if "ready" in str(p.state).lower()), None)
        except Exception:
            pass
        return our, their

    def dock(self):
        self.phase = "dock"
        self.ctl.rcs = True
        our = their = None
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            our, their = self.find_ports()
            if our is not None:
                break
            time.sleep(0.5)
        if our is None:
            raise RuntimeError("our own size1 docking port not found")
        self.log("ports_found", our=our.part.name,
                 their=their.part.name if their is not None else "packed",
                 their_state=str(their.state) if their is not None else "n/a")
        try:
            self.sc.target_vessel = self.iss()
            if their is not None:
                self.sc.target_docking_port = their
        except Exception:
            pass
        initial = (unit(their.direction(self.NR)) if their is not None
                   else unit(sub(our.position(self.NR), self.iss_pos())))
        self.aim(scale(initial, -1.0))
        cols, hold = self.rcs_columns()
        dt = 0.20
        started = time.monotonic()
        while time.monotonic() - started < 420:
            try:
                # The station packs/unpacks with range; always use fresh part
                # objects, and fall back to its orbit position while packed.
                fresh_our, fresh_their = self.find_ports()
                if fresh_our is not None:
                    our = fresh_our
                if fresh_their is not None:
                    their = fresh_their
                p_our = our.position(self.NR)
                if fresh_their is not None:
                    p_iss = their.position(self.NR)
                    d_iss = unit(their.direction(self.NR))
                else:
                    p_iss = self.iss_pos()
                    d_iss = unit(sub(p_our, p_iss))
                self.aim(scale(d_iss, -1.0))
                gap = dist(p_our, p_iss)
                if ("docked" in str(our.state).lower()
                        or (fresh_their is not None and "docked" in str(their.state).lower())):
                    self.log("docked", gap=round(gap, 3))
                    self.ctl.forward = self.ctl.up = self.ctl.right = 0.0
                    return True
                standoff = min(10.0, max(0.0, gap * 0.30))
                goal = add(p_iss, scale(d_iss, standoff))
                err = sub(goal, p_our)
                vr = self.relative_velocity()
                cap = max(0.20, min(2.5, gap * 0.05))
                wanted = scale(err, 0.05)
                if norm(wanted) > cap:
                    wanted = scale(unit(wanted), cap)
                inp = solve3(cols, sub(wanted, vr))
                k = hold / dt
                self.ctl.forward = max(-1.0, min(1.0, inp[0] * k))
                self.ctl.up = max(-1.0, min(1.0, inp[1] * k))
                self.ctl.right = max(-1.0, min(1.0, inp[2] * k))
                if int(time.monotonic() * 2) % 10 == 0:
                    self.log("dock_state", gap=round(gap, 2), rel_speed=round(norm(vr), 3),
                             fwd=round(self.ctl.forward, 2), up=round(self.ctl.up, 2),
                             right=round(self.ctl.right, 2))
            except Exception as exc:
                self.log("dock_step_error", reason=str(exc))
            time.sleep(dt)
        self.ctl.forward = self.ctl.up = self.ctl.right = 0.0
        self.log("dock_timeout")
        return False

    # ------------------------------------------------------- crew and reentry
    def crew_transfer(self):
        self.phase = "crew"
        v = self.refresh()
        pod = None
        for p in v.parts.all:
            if p.name == "mk1-3pod" and p.available_seats and p.available_seats >= 3:
                pod = p
                break
        if pod is None:
            pod = next((p for p in v.parts.all if p.available_seats and p.available_seats >= 3), None)
        if pod is None:
            raise RuntimeError("No recipient crew part found")
        for name in NAMES:
            member = self.sc.get_kerbal(name)
            self.sc.transfer_crew(member, pod)
            self.log("crew_transferred", name=name, part=pod.name,
                     seats_left=pod.available_seats)
        self.log("crew_list", crew=[k.name for k in self.sc.active_vessel.crew])

    def select_our_vessel(self):
        for cand in self.sc.vessels:
            if cand.name != "ISS" and any(k.name in NAMES for k in cand.crew):
                try:
                    self.sc.active_vessel = cand
                except Exception as exc:
                    self.log("switch_vessel_failed", reason=str(exc))
                break
        self.refresh()

    def undock(self):
        self.phase = "undock"
        for p in self.v.parts.docking_ports:
            if "docked" in str(p.state).lower():
                try:
                    p.undock()
                except Exception as exc:
                    self.log("undock_rpc_failed", reason=str(exc))
                    for m in p.part.modules:
                        if "DockingNode" in m.name:
                            for ev in m.events:
                                if "ndock" in ev:
                                    m.trigger_event(ev)
                break
        time.sleep(1.0)
        self.select_our_vessel()
        self.ctl.rcs = True
        self.ctl.forward = -0.35
        time.sleep(6.0)
        self.ctl.forward = 0.0
        self.log("separated", crew=[k.name for k in self.v.crew],
                 vessels=[(x.name, [k.name for k in x.crew]) for x in self.sc.vessels])

    def deorbit_and_land(self):
        self.phase = "deorbit"
        self.ensure_engine()
        self.aim(scale(unit(self.v.velocity(self.NR)), -1.0))
        self.ctl.throttle = 0.30
        started = time.monotonic()
        while time.monotonic() - started < 180:
            try:
                self.aim(scale(unit(self.v.velocity(self.NR)), -1.0))
                if self.v.orbit.periapsis_altitude < 45000:
                    break
            except Exception as exc:
                self.log("deorbit_step_error", reason=str(exc))
            time.sleep(0.10)
        self.ctl.throttle = 0.0
        self.log("deorbit_burn", per_alt=round(self.v.orbit.periapsis_altitude))
        for d in list(self.v.parts.decouplers):
            if d.part.name.startswith("Decoupler") and not d.decoupled:
                try:
                    d.decouple()
                except Exception as exc:
                    self.log("decouple_failed", reason=str(exc))
                break
        time.sleep(1.0)
        self.select_our_vessel()
        self.log("capsule_separated", mass=round(self.v.mass),
                 crew=[k.name for k in self.v.crew], stage=self.ctl.current_stage,
                 parachutes=len(self.v.parts.parachutes))
        self.aim(scale(unit(self.v.velocity(self.NR)), -1.0))
        # The ballistic coast from the deorbit burn to the upper atmosphere is
        # roughly half an orbit; use native time warp so landing is witnessed
        # within the practice window instead of waiting at 1x.
        for coast_attempt in range(4):
            try:
                alt_now = self.altitude()
                tta = self.v.orbit.time_to_periapsis
                if alt_now < 90000 or tta <= 40:
                    break
                self.log("reentry_coast", attempt=coast_attempt, alt=round(alt_now), tta=round(tta))
                self.warp_until(self.sc.ut + tta - 30, limit=120)
            except Exception as exc:
                self.log("reentry_warp_error", reason=str(exc))
                break
        self.refresh()
        started = time.monotonic()
        armed = False
        landed = False
        while time.monotonic() - started < 600:
            try:
                f = self.v.flight(self.earth.reference_frame)
                alt, spd = f.mean_altitude, f.speed
                if alt > 60000:
                    self.aim(scale(unit(self.v.velocity(self.NR)), -1.0))
                if not armed and alt < 8000:
                    for p in self.v.parts.parachutes:
                        try:
                            p.arm()
                        except Exception:
                            pass
                    armed = True
                    self.log("parachutes_armed", alt=round(alt), speed=round(spd))
                if alt < 4500 and spd < 320:
                    try:
                        self.ctl.parachutes = True
                    except Exception:
                        pass
                    for p in self.v.parts.parachutes:
                        if not p.deployed:
                            try:
                                p.deploy()
                            except Exception:
                                pass
                sit = self.v.situation.name
                if sit in ("landed", "splashed"):
                    landed = True
                    self.log("landed", situation=sit, alt=round(alt), speed=round(spd, 2),
                             crew=[k.name for k in self.v.crew],
                             recoverable=self.v.recoverable, vessel_id=self.v._object_id,
                             parachutes=[str(p.state) for p in self.v.parts.parachutes])
                    break
                if int(time.monotonic() * 2) % 20 == 0:
                    self.log("reentry", alt=round(alt), speed=round(spd, 1))
            except Exception as exc:
                self.log("reentry_step_error", reason=str(exc))
            time.sleep(0.15)
        self.ctl.throttle = 0.0
        if not landed:
            self.log("landing_timeout", situation=self.v.situation.name)
        return landed


def main():
    m = Mission()
    try:
        m.log("start", scene=m.conn.krpc.current_game_scene.name,
              vessel=m.v.name, mass=round(m.v.mass), stage=m.ctl.current_stage,
              crew=[k.name for k in m.v.crew])
        in_orbit = (m.v.situation.name in ("orbiting", "sub_orbital")
                    and m.altitude() > 100000
                    and m.v.orbit.apoapsis_altitude > 150000)
        if in_orbit:
            m.log("resume_from_orbit", apo=round(m.v.orbit.apoapsis_altitude),
                  per=round(m.v.orbit.periapsis_altitude),
                  inc=round(math.degrees(m.v.orbit.inclination), 3),
                  engines=m.engines())
            m.ensure_engine()
        else:
            delta, window, in_plane = m.launch_window()
            if abs(delta) > math.radians(1.2) and window and window > m.sc.ut + 10:
                m.log("waiting_for_window")
                m.warp_until(window - 5, limit=300)
                m.refresh()
                _, _, in_plane = m.launch_window()
            m.ascent(190000.0, in_plane)
            m.coast_and_circularize(190000.0)
        m.prepare_rendezvous_orbit()
        m.coarse_rendezvous()
        if m.dock():
            m.crew_transfer()
            m.undock()
            m.deorbit_and_land()
        m.log("done", vessels=[(x.name, [k.name for k in x.crew]) for x in m.sc.vessels])
    except Exception:
        m.log("fatal", traceback=traceback.format_exc())
    finally:
        try:
            m.ctl.throttle = 0.0
            m.ctl.forward = m.ctl.up = m.ctl.right = 0.0
        except Exception:
            pass
        try:
            m.sc.rails_warp_factor = 0
            m.sc.physics_warp_factor = 0
        except Exception:
            pass


if __name__ == "__main__":
    main()
