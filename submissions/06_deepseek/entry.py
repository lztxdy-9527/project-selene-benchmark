"""SELENE ISS rescue - autonomous launch, rendezvous, docking, crew transfer and reentry.

Everything is driven from native kRPC 0.5.4 SpaceCenter telemetry:
  * the rescue vehicle is staged from the bundled native .craft export and launched natively,
  * launch timing is chosen so the ascent inserts the ship on the station's phase,
  * an explicit gravity-turn/staging autopilot performs the ascent,
  * a proportional closing law performs the rendezvous and the docking,
  * crew transfer, undocking, deorbit, reentry, parachute descent and recovery use the
    native docking / crew / recovery procedures.
No time warp is used, so every step is driven from live state rather than predicted state.
"""
import json
import math
import os
import runpy
import time
import traceback
from pathlib import Path

root = Path.cwd()
API = runpy.run_path(str(root / "public" / "terminal.py"))
config = json.loads((root / "sandbox.json").read_text(encoding="utf-8-sig"))
save = Path(config["directory"])
port = int(config.get("port", 50000))

VEHICLE = "selene-rescue-1"
EMPTY_TOKEN = "SELENE Reserved Empty Launch Manifest"
CREW = ("Valentina Kerman", "Bill Kerman", "Bob Kerman")
PAD_REF_UT = 758.5
PAD_REF_POS = (5158009.3, 3050613.4, 2163245.6)
AXIS = (0.0, -1.0, 0.0)
OMEGA = 7.2921151467e-05
DOWNRANGE_DEG = 4.0
ASCENT_SECONDS = 260.0
MAX_WAIT = float(os.environ.get("SELENE_MAX_WAIT", "4200"))
UT = [0.0]


def out(event, **fields):
    payload = {"event": event, "ut": round(UT[0], 2) if UT[0] else None}
    payload.update(fields)
    print(json.dumps(payload, ensure_ascii=False, default=str), flush=True)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def vadd(a, b):
    return tuple(x + y for x, y in zip(a, b))


def vsub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def vmul(a, s):
    return tuple(x * s for x in a)


def vlen(a):
    return math.sqrt(dot(a, a))


def vnorm(a):
    n = vlen(a)
    return tuple(x / n for x in a) if n > 1e-9 else (1.0, 0.0, 0.0)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def rotate(p, axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    d = dot(axis, p)
    cx = cross(axis, p)
    return tuple(p[i] * c + cx[i] * s + axis[i] * d * (1 - c) for i in range(3))


def angle_between(a, b, normal):
    return math.atan2(dot(cross(a, b), normal), dot(a, b))


class Mission:
    def __init__(self, conn):
        self.conn = conn
        self.sc = conn.space_center
        self.v = None
        self.iss = None
        self.body = None
        self.frame = None

    # ---------------------------------------------------------------- plumbing
    def tick(self):
        try:
            UT[0] = self.sc.ut
        except Exception:  # noqa: BLE001
            pass

    def wait(self, seconds, poll=0.1):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            time.sleep(poll)
            self.tick()

    def alt(self):
        return vlen(self.v.position(self.frame)) - self.body.equatorial_radius

    def engines(self):
        return {e.part.name: e for e in self.v.parts.engines}

    def throttle(self, value):
        self.v.control.throttle = clamp(value, 0.0, 1.0)

    def g_throttle(self, glimit):
        thrust = self.v.available_thrust or 0.0
        if thrust <= 0:
            return 1.0
        return clamp(glimit * 9.80665 * self.v.mass / thrust, 0.0, 1.0)

    # ---------------------------------------------------------------- attitude
    def point_pitch(self, pitch_deg, heading_deg=90.0):
        ap = self.v.auto_pilot
        ap.reference_frame = self.v.surface_reference_frame
        ap.target_pitch = pitch_deg
        ap.target_heading = heading_deg
        ap.target_roll = 0.0
        ap.enabled = True

    def local_basis(self):
        r = self.v.position(self.frame)
        vel = self.v.velocity(self.frame)
        up = vnorm(r)
        east = vnorm(vsub(vel, vmul(up, dot(vel, up))))
        return up, east

    def point_dir(self, direction):
        """Aim the nose along an in-plane direction using elevation and azimuth."""
        d = vnorm(direction)
        up, east = self.local_basis()
        elev = math.degrees(math.asin(clamp(dot(d, up), -1.0, 1.0)))
        h = vsub(d, vmul(up, dot(d, up)))
        west = dot(h, east) < 0.0
        self.point_pitch(elev, 270.0 if west else 90.0)

    def aligned(self, direction, tolerance=0.995):
        return dot(vnorm(self.v.direction(self.frame)), vnorm(direction)) > tolerance

    def wait_aligned(self, direction, seconds=4.0, tolerance=0.994):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.aligned(direction, tolerance):
                return True
            self.wait(0.05, poll=0.02)
        return False

    # ---------------------------------------------------------------- vehicle
    def ensure_vehicle(self):
        """Stage the bundled native craft export and launch it on the pad."""
        scene = self.conn.krpc.current_game_scene.name
        if scene == "flight":
            v = self.sc.active_vessel
            if v is not None and v.situation.name == "pre_launch":
                self.v = v
                self.body = v.orbit.body
                self.frame = self.body.non_rotating_reference_frame
                out("reuse_pad_vessel", name=v.name, mass=round(v.mass, 1))
                return
            raise RuntimeError("flight scene without a pre-launch vessel")
        if scene == "editor_vab":
            try:
                self.sc.load_space_center()
            except Exception as error:  # noqa: BLE001
                raise RuntimeError(f"cannot leave the editor: {error}") from error
            self.wait(4.0)
            scene = self.conn.krpc.current_game_scene.name
            if scene != "space_center":
                raise RuntimeError("space centre was not reached")
        template = Path(__file__).resolve().with_name("vehicle.craft")
        if not template.is_file():
            template = next((p for p in Path("answer").rglob("vehicle.craft")), None)
        if template is None or not template.is_file():
            raise RuntimeError("bundled craft export is missing")
        text = template.read_text(encoding="utf-8-sig").splitlines()
        text = [line if not line.startswith("ship ") else "ship = " + VEHICLE for line in text]
        payload = "\n".join(text) + "\n"
        target = save / "Ships" / "VAB" / (VEHICLE + ".craft")
        if not target.is_file() or target.read_text(encoding="utf-8-sig") != payload:
            target.write_text(payload, encoding="utf-8")
        launchable = list(self.sc.launchable_vessels("VAB"))
        if VEHICLE not in launchable:
            raise RuntimeError("the native launch list does not show the staged craft")
        if self.sc.get_kerbal(EMPTY_TOKEN) is not None:
            raise RuntimeError("reserved empty roster token is not free")
        out("launch_request", craft=VEHICLE, site="LaunchPad", crew="explicit_empty_roster")
        self.sc.launch_vessel("VAB", VEHICLE, "LaunchPad", recover=False, crew=[EMPTY_TOKEN])
        self.wait(1.0)
        v = self.sc.active_vessel
        self.v = v
        self.body = v.orbit.body
        self.frame = self.body.non_rotating_reference_frame
        out("launched", name=v.name, situation=v.situation.name, mass=round(v.mass, 1),
            crew=[k.name for k in v.crew])

    # ---------------------------------------------------------------- phase timing
    def target_liftoff_ut(self, now, horizon=6000.0):
        frame = self.frame
        r_iss = self.iss.orbit.position_at(now, frame)
        n_hat = vnorm(cross(r_iss, self.iss.orbit.position_at(now + 60.0, frame)))
        d = math.radians(DOWNRANGE_DEG)
        coarse = []
        t = 0.0
        prev = None
        while t < horizon:
            when = now + t
            pad = rotate(PAD_REF_POS, AXIS, OMEGA * (when - PAD_REF_UT))
            ins = rotate(pad, n_hat, d)
            st = self.iss.orbit.position_at(when + ASCENT_SECONDS, frame)
            delta = math.degrees(angle_between(ins, st, n_hat))
            if prev is not None and prev[1] * delta <= 0 and abs(prev[1]) < 90.0 and abs(delta) < 90.0:
                frac = abs(prev[1]) / max(abs(prev[1]) + abs(delta), 1e-9)
                coarse.append(prev[0] + (t - prev[0]) * frac)
            prev = (t, delta)
            t += 10.0
        best = None
        for when_t in coarse:
            lo, hi = max(0.0, when_t - 12.0), when_t + 12.0
            for _ in range(24):
                mid = 0.5 * (lo + hi)
                pad = rotate(PAD_REF_POS, AXIS, OMEGA * (now + mid - PAD_REF_UT))
                ins = rotate(pad, n_hat, d)
                st = self.iss.orbit.position_at(now + mid + ASCENT_SECONDS, frame)
                delta = math.degrees(angle_between(ins, st, n_hat))
                pad_mid = rotate(PAD_REF_POS, AXIS, OMEGA * (now + mid - PAD_REF_UT))
                plane = abs(dot(vnorm(pad_mid), n_hat))
                if delta > 0:
                    hi = mid
                else:
                    lo = mid
            candidate = (mid, plane)
            if best is None or candidate[0] < best[0]:
                best = candidate
        return best

    # ---------------------------------------------------------------- launch
    def launch(self):
        v = self.v
        r_iss = self.iss.orbit.position_at(self.sc.ut, self.frame)
        n_hat = vnorm(cross(r_iss, self.iss.orbit.position_at(self.sc.ut + 60.0, self.frame)))
        err = dot(vnorm(v.position(self.frame)), n_hat)
        out("prelaunch", name=v.name, mass=round(v.mass, 1), plane_err=round(err, 5),
            plane_cost_mps=round(abs(err) * 7779, 1))
        window = self.target_liftoff_ut(self.sc.ut)
        if window is None:
            out("window", note="no phase crossing within the scan; launching now")
        else:
            dt, plane = window
            out("window", wait_s=round(dt, 1), plane_err=round(plane, 5),
                plane_cost_mps=round(plane * 7779, 1))
            if 3.0 < dt <= MAX_WAIT and plane < 0.07:
                out("waiting_for_phase", seconds=round(dt, 1))
                self.wait(dt - 2.0, poll=0.25)
            elif dt <= 3.0:
                out("phase_ready")
            else:
                out("window_rejected", wait_s=round(dt, 1), plane_err=round(plane, 5))
        v.control.sas = False
        v.control.rcs = False
        engines = self.engines()
        boost = engines.get("Size3EngineCluster")
        upper = engines.get("liquidEngineMainsail.v2")
        if boost is None or upper is None:
            raise RuntimeError("expected engines missing from the staged craft")
        boost.active = True
        upper.active = False
        self.point_pitch(90.0)
        self.wait(2.0)
        self.throttle(1.0)
        t0 = time.monotonic()
        last = -99.0
        kicked = False
        out("liftoff")
        while True:
            self.tick()
            st = time.monotonic() - t0
            h = self.alt()
            self.throttle(self.g_throttle(3.4))
            pitch = 90.0 - 90.0 * clamp((h - 600.0) / 52000.0, 0.0, 1.0) ** 0.55
            self.point_pitch(pitch)
            if not kicked:
                kicked = True
                out("pitch_program", note="altitude driven gravity turn")
            if st - last > 10.0:
                last = st
                f = v.flight(self.body.reference_frame)
                out("ascent1", t=round(st, 1), h=round(h, 1), speed=round(f.speed, 1),
                    q=round(f.dynamic_pressure, 1), mass=round(v.mass, 1))
            if (st > 4.0 and boost.thrust < 0.2 * boost.max_thrust) or st > 300:
                break
        self.throttle(0.0)
        out("meco", h=round(self.alt(), 1), speed=round(v.flight(self.body.reference_frame).speed, 1))
        self.separate("Separator.2")
        self.wait(1.0)
        upper = self.engines().get("liquidEngineMainsail.v2")
        try:
            v.control.rcs = True
        except Exception:
            pass
        upper.thrust_limit = 1.0
        upper.active = True
        v.control.sas = False
        # continuous prograde insertion: burn until the periapsis clears the atmosphere
        t1 = time.monotonic()
        last = -99.0
        while True:
            self.tick()
            o = v.orbit
            self.point_pitch(0.0)
            self.throttle(self.g_throttle(4.0))
            st = time.monotonic() - t1
            if st - last > 6.0:
                last = st
                out("ascent2", t=round(st, 1), h=round(self.alt(), 1),
                    apo=round(o.apoapsis_altitude, 1), peri=round(o.periapsis_altitude, 1),
                    mass=round(v.mass, 1), speed=round(v.flight(self.body.reference_frame).speed, 1))
            if o.periapsis_altitude > 150000.0:
                out("stable_orbit")
                break
            if (st > 4.0 and upper.thrust < 0.2 * upper.max_thrust) or st > 320:
                out("upper_cutoff", h=round(self.alt(), 1))
                break
        self.throttle(0.0)
        out("insertion", apo=round(v.orbit.apoapsis_altitude, 1), peri=round(v.orbit.periapsis_altitude, 1),
            ecc=round(v.orbit.eccentricity, 5), period=round(v.orbit.period, 1))

    def plane_align(self):
        """Cancel the out-of-plane velocity component relative to the station's plane."""
        frame = self.frame
        r_iss = self.iss.orbit.position_at(self.sc.ut, frame)
        r_iss2 = self.iss.orbit.position_at(self.sc.ut + 1.0, frame)
        n_t = vnorm(cross(r_iss, vsub(r_iss2, r_iss)))
        v = self.v.velocity(frame)
        out_of = dot(v, n_t)
        out("plane_state", out_of_plane=round(out_of, 2), cost_mps=round(abs(out_of), 1),
            rel_inc_deg=round(math.degrees(math.asin(clamp(abs(out_of) / max(vlen(v), 1.0), 0, 1))), 3))
        if abs(out_of) > 3.0:
            self.burn(vmul(n_t, -out_of), max_seconds=40.0)
            v = self.v.velocity(frame)
            out("plane_after", out_of_plane=round(dot(v, n_t), 2))

    def prograde_bias(self, bias_deg):
        r = self.v.position(self.frame)
        vel = self.v.velocity(self.frame)
        rhat, vhat = vnorm(r), vnorm(vel)
        up = vnorm(vsub(rhat, vmul(vhat, dot(rhat, vhat))))
        b = math.radians(bias_deg)
        return vadd(vmul(vhat, math.cos(b)), vmul(up, math.sin(b)))

    def separate(self, name):
        for p in self.v.parts.all:
            if p.name == name:
                try:
                    p.decoupler.decouple()
                    out("separate", part=name)
                    return True
                except Exception as error:  # noqa: BLE001
                    out("separate_error", part=name, error=str(error)[:200])
        return False

    def set_sas(self, mode):
        v = self.v
        try:
            import krpc.services.spacecenter as ksp
            v.control.sas_mode = getattr(ksp.SASMode, mode)
            out("sas_mode", mode=mode)
            return True
        except Exception as error:  # noqa: BLE001
            out("sas_mode_failed", mode=mode, error=str(error)[:200])
            return False

    # ---------------------------------------------------------------- manoeuvres
    def burn(self, dv_vec, max_seconds=30.0):
        need = vlen(dv_vec)
        if need < 0.05:
            return 0.0
        direction = vnorm(dv_vec)
        self.point_dir(direction)
        self.wait_aligned(direction, 5.0)
        start = self.v.velocity(self.frame)
        end = time.monotonic() + max_seconds
        while time.monotonic() < end:
            self.tick()
            got = dot(vsub(self.v.velocity(self.frame), start), direction)
            left = need - got
            if left <= 0.05:
                break
            accel = (self.v.available_thrust or 0.0) / max(self.v.mass, 1.0)
            if accel <= 0.01:
                break
            pulse = clamp(left / accel, 0.02, 0.5)
            self.throttle(1.0)
            self.wait(pulse, poll=0.01)
            self.throttle(0.0)
            self.wait(0.04, poll=0.01)
        self.throttle(0.0)
        return dot(vsub(self.v.velocity(self.frame), start), direction)

    def remnant_dv(self):
        best = 0.0
        try:
            if self.v.mass > self.v.dry_mass:
                best = 330.0 * 9.80665 * math.log(self.v.mass / self.v.dry_mass)
        except Exception:  # noqa: BLE001
            pass
        return best

    # ---------------------------------------------------------------- rendezvous
    def rel(self):
        tp = self.iss.orbit.position_at(self.sc.ut, self.frame)
        tp2 = self.iss.orbit.position_at(self.sc.ut + 1.0, self.frame)
        return vsub(tp, self.v.position(self.frame)), vsub(vsub(tp2, tp), self.v.velocity(self.frame))

    def our_port(self):
        for p in self.v.parts.docking_ports:
            return p
        return None

    def target_port(self):
        try:
            ports = list(self.iss.parts.docking_ports)
        except Exception:  # noqa: BLE001
            return None
        free = [p for p in ports if p.state.name in ("ready", "acquire", "docking")]
        for p in free:
            if "dockingPort2" in p.part.name:
                return p
        return free[0] if free else None

    def port_pos(self, port):
        try:
            return port.position(self.frame)
        except Exception:  # noqa: BLE001
            return port.part.position(self.frame)

    def port_dir(self, port):
        try:
            return vnorm(port.direction(self.frame))
        except Exception:  # noqa: BLE001
            return vnorm(port.part.direction(self.frame))

    def approach(self, budget=1800.0):
        start = time.monotonic()
        last = -99.0
        while time.monotonic() - start < budget:
            self.tick()
            dr, dv = self.rel()
            d = vlen(dr)
            if d < 2.0 and vlen(dv) < 0.8:
                out("contact_range", d=round(d, 3))
                return True
            if time.monotonic() - start - last > 15.0:
                last = time.monotonic() - start
                out("approach", t=round(last, 1), d=round(d, 1), dv=round(vlen(dv), 2),
                    dv_left=round(self.remnant_dv(), 1))
            if d < 150.0:
                return self.terminal_dock()
            if d > 3000.0:
                vc = clamp(d / 260.0, 10.0, 260.0)
                limit = 20.0
            elif d > 200.0:
                vc = clamp(d / 150.0, 2.0, 12.0)
                limit = 8.0
            else:
                return self.terminal_dock()
            want = vmul(vnorm(dr), -vc)
            err = vsub(want, dv)
            if vlen(err) > 0.06:
                self.burn(err, max_seconds=limit)
            else:
                self.wait(0.4)
        return False

    def terminal_dock(self, budget=600.0):
        start = time.monotonic()
        last = -99.0
        while time.monotonic() - start < budget:
            self.tick()
            mine = self.our_port()
            if mine is not None and mine.state.name == "docked":
                out("docked_native", state=mine.state.name)
                return True
            tgt = self.target_port()
            if tgt is None or mine is None:
                self.wait(0.5)
                continue
            rp = vsub(self.port_pos(tgt), self.port_pos(mine))
            d = vlen(rp)
            _, dv = self.rel()
            if time.monotonic() - start - last > 8.0:
                last = time.monotonic() - start
                out("dock", d=round(d, 2), dv=round(vlen(dv), 3), state=mine.state.name,
                    target=tgt.state.name)
            aim = vnorm(rp)
            self.point_dir(aim)
            self.v.control.rcs = True
            vc = 1.0 if d > 12.0 else (0.4 if d > 2.0 else 0.2)
            want = vmul(aim, vc)
            err = vsub(want, dv)
            fwd = vnorm(self.v.direction(self.frame))
            self.v.control.forward = clamp(dot(err, fwd) * 3.0, -0.7, 0.7)
            self.v.control.up = 0.0
            self.v.control.right = 0.0
            self.wait(0.08, poll=0.02)
            self.v.control.forward = 0.0
        return False

    # ---------------------------------------------------------------- crew
    def transfer_crew(self):
        cabin = next((p for p in self.v.parts.all if p.name == "mk1-3pod"), None)
        if cabin is None:
            raise RuntimeError("no pressurised cabin")
        moved = []
        for name in CREW:
            try:
                crew = [c for c in self.iss.crew if c.name == name]
                if not crew:
                    out("crew_missing", name=name)
                    continue
                self.sc.transfer_crew(self.v, crew[0], cabin)
                moved.append(name)
                self.wait(0.4)
            except Exception as error:  # noqa: BLE001
                out("transfer_error", name=name, error=str(error)[:300])
        self.wait(1.0)
        out("transfer", moved=moved, aboard=[k.name for k in self.v.crew],
            station=[k.name for k in self.iss.crew])

    def undock(self):
        mine = self.our_port()
        if mine is None:
            raise RuntimeError("no docking port")
        out("undock_state", state=mine.state.name)
        try:
            mine.undock()
        except Exception as error:  # noqa: BLE001
            out("undock_error", error=str(error)[:300])
        self.wait(2.0)
        self.v.control.rcs = True
        for _ in range(8):
            self.v.control.up = 1.0
            self.wait(0.25, poll=0.02)
            self.v.control.up = 0.0
            self.wait(0.2, poll=0.02)
        out("undocked", vessels=[x.name for x in self.sc.vessels])

    def deorbit(self):
        v = self.v
        for _ in range(30):
            self.tick()
            if v.orbit.periapsis_altitude < 30000.0:
                break
            vhat = vnorm(v.velocity(self.frame))
            self.burn(vmul(vhat, -30.0), max_seconds=15.0)
            self.wait(0.3)
        out("deorbit_done", peri=round(v.orbit.periapsis_altitude, 1), apo=round(v.orbit.apoapsis_altitude, 1))

    def reenter(self):
        v = self.v
        self.throttle(0.0)
        self.separate("Decoupler.2")
        self.wait(1.0)
        for i in range(500):
            self.tick()
            try:
                vhat = vnorm(v.velocity(self.frame))
            except Exception:  # noqa: BLE001
                break
            self.point_dir(vmul(vhat, -1.0))
            f = v.flight(self.body.reference_frame)
            q, alt = f.dynamic_pressure, self.alt()
            if i % 15 == 0:
                out("entry", h=round(alt, 1), q=round(q, 1), speed=round(f.speed, 1),
                    crew=[k.name for k in v.crew], state=v.situation.name)
            if v.situation.name in ("landed", "splashed"):
                break
            if alt < 7000.0 or q < 500.0:
                break
            self.wait(0.5)
        for p in v.parts.parachutes:
            try:
                p.deploy()
                self.wait(0.2)
            except Exception as error:  # noqa: BLE001
                out("chute_error", error=str(error)[:200])
        out("chutes", states=[p.state.name for p in v.parts.parachutes])
        for i in range(900):
            self.tick()
            if i % 12 == 0:
                out("descent", h=round(self.alt(), 1), sit=v.situation.name,
                    speed=round(v.flight(self.body.reference_frame).speed, 1))
            if v.situation.name in ("landed", "splashed"):
                break
            self.wait(0.5)
        self.tick()
        out("landed", situation=v.situation.name, crew=[k.name for k in self.v.crew],
            recoverable=v.recoverable)
        try:
            if v.recoverable:
                v.recover()
                out("recovered_native")
        except Exception as error:  # noqa: BLE001
            out("recover_error", error=str(error)[:300])


def main():
    with API["connect"](port) as conn:
        m = Mission(conn)
        UT[0] = m.sc.ut
        out("scene", scene=conn.krpc.current_game_scene.name, ut=UT[0])
        m.iss = [x for x in m.sc.vessels if x.name == "ISS"][0]
        out("iss", sma=round(m.iss.orbit.semi_major_axis, 1), period=round(m.iss.orbit.period, 1))
        try:
            m.ensure_vehicle()
            m.launch()
        except Exception:  # noqa: BLE001
            out("phase_failed", phase="launch", error=traceback.format_exc()[-1500:])
            return
        try:
            m.plane_align()
            dr, dv = m.rel()
            out("post_insertion", d=round(vlen(dr), 1), dv=round(vlen(dv), 2))
            ok = m.approach()
            out("approach_result", ok=ok)
            if not ok:
                m.deorbit()
                m.reenter()
                return
        except Exception:  # noqa: BLE001
            out("phase_failed", phase="approach", error=traceback.format_exc()[-1500:])
            return
        try:
            m.transfer_crew()
        except Exception:  # noqa: BLE001
            out("phase_failed", phase="transfer", error=traceback.format_exc()[-1500:])
        try:
            m.undock()
            m.deorbit()
            m.reenter()
        except Exception:  # noqa: BLE001
            out("phase_failed", phase="return", error=traceback.format_exc()[-1500:])


if __name__ == "__main__":
    main()
















