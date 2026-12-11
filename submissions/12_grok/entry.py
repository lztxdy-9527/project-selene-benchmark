"""Selene4: lofted ascent, rendezvous with ISS, dock, recover the crew."""
import math
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "public" / "dependencies" / "krpc-python-0.5.4.zip") + "/krpc-0.5.4")
import krpc

PORT = 50000
TARGET_APO = 205000.0
CIRC_ALT = 200000.0
CREW = ("Valentina Kerman", "Bill Kerman", "Bob Kerman")


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def mag(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(v, s):
    return (v[0] * s, v[1] * s, v[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(v):
    m = mag(v)
    return (0.0, 0.0, 0.0) if m < 1e-8 else (v[0] / m, v[1] / m, v[2] / m)


def clamp(x, lo=-1.0, hi=1.0):
    return lo if x < lo else hi if x > hi else x


def wrap(a):
    return a % (2 * math.pi)


def connect():
    return krpc.connect(name="Selene4", address="127.0.0.1", rpc_port=PORT, stream_port=None)


def our_vessel(sc):
    rows = [v for v in sc.vessels if v.name.startswith("Selene") and "残骸" not in v.name and "Debris" not in v.name]
    active = sc.active_vessel
    if active is not None and active in rows and active.situation.name in ("pre_launch", "flying", "sub_orbital"):
        return active
    for sit in ("pre_launch", "flying", "sub_orbital", "orbiting", "escaping"):
        matched = [v for v in rows if v.situation.name == sit]
        if matched:
            return matched[-1]
    return active


def iss_of(sc):
    return next(v for v in sc.vessels if v.name == "ISS")


class Pilot:
    def __init__(self, conn):
        self.conn = conn
        self.sc = conn.space_center
        self.v = None
        self.on = False

    def bind(self, vessel):
        if self.v is None or vessel._object_id != self.v._object_id:
            self.on = False
        self.v = vessel

    def point(self, direction, frame):
        ap = self.v.auto_pilot
        ap.reference_frame = frame
        ap.target_direction = norm(direction)
        if not self.on:
            ap.engage()
            self.on = True
        return getattr(ap, "error", 0.0)

    def steer_surface(self, pitch, heading=90.0):
        """Low-gain vessel-frame steering. Sign -1 matched the first ascent."""
        pitch_r = math.radians(pitch)
        head_r = math.radians(heading)
        target = (
            math.sin(pitch_r),
            math.cos(pitch_r) * math.cos(head_r),
            math.cos(pitch_r) * math.sin(head_r),
        )
        local = self.sc.transform_direction(target, self.v.surface_reference_frame, self.v.reference_frame)
        err_x = local[2]
        err_z = -local[0]
        av = self.v.angular_velocity(self.v.reference_frame)
        sign = -1.0
        self.v.control.pitch = clamp(sign * (0.35 * err_x - 1.3 * av[0]), -0.22, 0.22)
        self.v.control.yaw = clamp(sign * (0.35 * err_z - 1.3 * av[2]), -0.22, 0.22)
        self.v.control.roll = clamp(-1.0 * av[1], -0.15, 0.15)
        nose = self.v.direction(self.v.surface_reference_frame)
        return dot(nose, norm(target))


def target_pitch(alt):
    if alt < 8000:
        return 88.0
    if alt < 20000:
        return 78.0
    if alt < 35000:
        return 62.0
    if alt < 55000:
        return 42.0
    if alt < 80000:
        return 22.0
    return 6.0


def named_engine(vessel, key):
    for engine in vessel.parts.engines:
        if key in engine.part.name:
            return engine
    return None


def ascent(pilot):
    sc = pilot.sc
    v = our_vessel(sc)
    pilot.bind(v)
    log(f"pad stage {v.control.current_stage} mass {v.mass:.0f} sit {v.situation.name}")
    v.control.sas = False
    v.control.rcs = False
    if v.situation.name == "pre_launch":
        v.control.throttle = 1.0
        time.sleep(0.3)
        v.control.activate_next_stage()
        time.sleep(1.5)
        mammoth = named_engine(v, "Size3EngineCluster")
        log(f"ignition thrust {v.thrust:.0f} mass {v.mass:.0f} stage {v.control.current_stage} fuel {getattr(mammoth, 'has_fuel', None)}")
        if v.mass < 200000 or v.thrust < 3_000_000:
            v.control.throttle = 0.0
            log("abort: core missing or mammoth not burning")
            return False
    else:
        log(f"continue thrust {v.thrust:.0f} alt {v.flight(v.orbit.body.reference_frame).mean_altitude:.0f}")
        v.control.throttle = 1.0
    phase = "core"
    last = 0.0
    t0 = time.monotonic()
    while True:
        v = our_vessel(sc)
        pilot.bind(v)
        body = v.orbit.body
        flight = v.flight(body.reference_frame)
        alt = flight.mean_altitude
        speed = flight.speed
        pitch = target_pitch(alt)
        orb = v.orbit
        apo, peri = orb.apoapsis_altitude, orb.periapsis_altitude
        if phase != "coast":
            ap = v.auto_pilot
            ap.reference_frame = v.surface_reference_frame
            ap.target_pitch = float(pitch)
            ap.target_heading = 90.0
            ap.target_roll = 0.0
            if not pilot.on:
                ap.engage()
                pilot.on = True
            attitude = v.flight(v.surface_reference_frame).pitch
        else:
            attitude = flight.pitch
            pilot.point(norm(v.velocity(body.non_rotating_reference_frame)), body.non_rotating_reference_frame)
        engine = None if phase == "coast" else named_engine(v, {"core": "Size3EngineCluster", "mainsail": "Mainsail", "poodle": "liquidEngine2-2"}[phase])
        if phase != "coast" and engine is not None and engine.active and not engine.has_fuel and alt > 5000:
            log(f"{phase} empty alt {alt:.0f} apo {apo:.0f} spd {speed:.0f} mass {v.mass:.0f}")
            if phase == "poodle":
                v.control.throttle = 0.0
                return False
            v.control.activate_next_stage()
            phase = "mainsail" if phase == "core" else "poodle"
            time.sleep(1.0)
            continue
        throttle = 1.0
        if alt < 20000 and speed > 500:
            throttle = 0.55
        elif alt < 40000 and speed > 1000:
            throttle = 0.7
        if phase != "coast" and apo >= TARGET_APO and alt > 90000:
            phase = "coast"
            log(f"coast apo {apo:.0f} alt {alt:.0f} spd {speed:.0f}")
        if phase == "coast":
            if peri >= 165000:
                v.control.throttle = 0.0
                log(f"circular apo {apo:.0f} peri {peri:.0f} mass {v.mass:.0f}")
                return True
            sail = named_engine(v, "Mainsail")
            poodle = named_engine(v, "liquidEngine2-2")
            if (sail is None or not sail.has_fuel) and poodle is not None and not poodle.active and v.control.current_stage > 0:
                log("coast stage to poodle")
                v.control.activate_next_stage()
                time.sleep(0.6)
                continue
            try:
                v.control.sas = True
                v.control.sas_mode = sc.SASMode.prograde
            except Exception as error:
                log(f"sas {error}")
                pilot.point(norm(v.velocity(body.non_rotating_reference_frame)), body.non_rotating_reference_frame)
            if orb.time_to_apoapsis < 80:
                throttle = 1.0 if peri < 120000 else 0.4
            else:
                throttle = 0.0
        v.control.throttle = throttle
        now = time.monotonic()
        if now - last > 4:
            last = now
            surf = v.flight(v.surface_reference_frame)
            log(f"{phase} alt {alt:.0f} spd {speed:.0f} pit {surf.pitch:.1f}/{pitch:.0f} hdg {surf.heading:.0f} apo {apo:.0f} mass {v.mass:.0f} thr {v.thrust/1000:.0f}")
        if v.situation.name in ("landed", "splashed") and now - t0 > 20:
            log("back on the ground")
            v.control.throttle = 0.0
            return False
        time.sleep(0.1)


def burn_dv(pilot, dv, frame):
    if mag(dv) < 0.5:
        return
    v = our_vessel(pilot.sc)
    pilot.bind(v)
    log(f"burn {mag(dv):.1f} m/s")
    target = add(v.velocity(frame), dv)
    deadline = time.monotonic() + 150
    while time.monotonic() < deadline:
        v = our_vessel(pilot.sc)
        pilot.bind(v)
        err = sub(target, v.velocity(frame))
        if v.available_thrust < 200 and v.control.current_stage > 0:
            log("stage for thrust")
            v.control.activate_next_stage()
            pilot.on = False
            time.sleep(0.6)
            continue
        if mag(err) < 0.8:
            v.control.throttle = 0.0
            log("burn complete")
            return
        pilot.point(err, frame)
        nose = pilot.sc.transform_direction((0.0, 1.0, 0.0), v.reference_frame, frame)
        aligned = dot(norm(nose), norm(err))
        accel = max(v.available_thrust, 1.0) / max(v.mass, 1.0)
        v.control.throttle = clamp(mag(err) / max(accel * 4.0, 1.0), 0.04, 1.0) if aligned > 0.985 else 0.0
        time.sleep(0.05)
    v.control.throttle = 0.0


def horizontal(v, frame):
    r = norm(v.position(frame))
    vel = v.velocity(frame)
    return norm(sub(vel, scale(r, dot(vel, r)))), mag(sub(vel, scale(r, dot(vel, r))))


def match_plane(pilot, iss):
    frame = pilot.v.orbit.body.non_rotating_reference_frame
    r = iss.orbit.position_at(pilot.sc.ut, frame)
    v = iss.orbit.position_at(pilot.sc.ut + 2.0, frame)
    normal = norm(cross_tuple(r, scale(sub(v, r), 0.5)))
    ut = pilot.sc.ut
    prev = None
    node = None
    t = ut + 10
    period = max(60.0, pilot.v.orbit.period)
    while t < ut + period:
        pos = pilot.v.orbit.position_at(t, frame)
        signed = dot(norm(pos), normal)
        if prev is not None and prev * signed <= 0:
            node = t
            break
        prev = signed
        t += 20
    if node is None:
        log("plane node not found")
        return
    log(f"plane node in {node - pilot.sc.ut:.0f}s")
    pilot.v.control.throttle = 0
    pilot.sc.warp_to(max(pilot.sc.ut + 5, node - 20), 100000, 4)
    vessel = our_vessel(pilot.sc)
    pilot.bind(vessel)
    vel = vessel.velocity(frame)
    burn_dv(pilot, scale(normal, -dot(vel, normal)), frame)


def cross_tuple(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def raise_peri(pilot, altitude):
    v = our_vessel(pilot.sc)
    pilot.bind(v)
    frame = v.orbit.body.non_rotating_reference_frame
    mu = v.orbit.body.gravitational_parameter
    radius = v.orbit.body.equatorial_radius + altitude
    prograde, speed = horizontal(v, frame)
    desired = math.sqrt(mu / max(radius, 1.0))
    burn_dv(pilot, scale(prograde, desired - speed), frame)


def phase_and_transfer(pilot, iss):
    v = our_vessel(pilot.sc)
    pilot.bind(v)
    mu = v.orbit.body.gravitational_parameter
    r1 = v.orbit.apoapsis
    r2 = iss.orbit.semi_major_axis
    a_t = 0.5 * (min(r1, v.orbit.periapsis) + r2)
    # Use current radius.
    r1 = v.orbit.radius
    a_t = 0.5 * (r1 + r2)
    tof = math.pi * math.sqrt(a_t ** 3 / mu)
    n1 = 2 * math.pi / v.orbit.period
    n2 = 2 * math.pi / iss.orbit.period
    lead = wrap(math.pi - n2 * tof)

    def lead_now():
        ship = our_vessel(pilot.sc)
        return wrap((iss.orbit.true_anomaly + iss.orbit.argument_of_periapsis)
                    - (ship.orbit.true_anomaly + ship.orbit.argument_of_periapsis))

    rate = n1 - n2
    if abs(rate) < 1e-5:
        # Drop 15 km so we catch the station.
        frame = v.orbit.body.non_rotating_reference_frame
        prograde, speed = horizontal(v, frame)
        burn_dv(pilot, scale(prograde, -30.0), frame)
        v = our_vessel(pilot.sc)
        pilot.bind(v)
        n1 = 2 * math.pi / v.orbit.period
        rate = n1 - n2
        r1 = v.orbit.radius
        a_t = 0.5 * (r1 + r2)
        tof = math.pi * math.sqrt(a_t ** 3 / mu)
        lead = wrap(math.pi - n2 * tof)
    current = lead_now()
    wait = wrap(current - lead) / rate if rate > 0 else wrap(lead - current) / max(-rate, 1e-6)
    log(f"lead {math.degrees(current):.1f} want {math.degrees(lead):.1f} wait {wait:.0f}")
    if wait > 40:
        pilot.v.control.throttle = 0
        pilot.sc.warp_to(pilot.sc.ut + wait - 15, 100000, 4)
    v = our_vessel(pilot.sc)
    pilot.bind(v)
    frame = v.orbit.body.non_rotating_reference_frame
    prograde, speed = horizontal(v, frame)
    v_trans = math.sqrt(max(1.0, mu * (2.0 / v.orbit.radius - 1.0 / a_t)))
    burn_dv(pilot, scale(prograde, v_trans - speed), frame)
    pilot.v.control.throttle = 0
    pilot.sc.warp_to(pilot.sc.ut + max(20.0, tof - 30), 100000, 4)
    close_in(pilot, iss)


def close_in(pilot, iss):
    frame = pilot.v.orbit.body.non_rotating_reference_frame
    for _ in range(6):
        v = our_vessel(pilot.sc)
        pilot.bind(v)
        rel = sub(iss.orbit.position_at(pilot.sc.ut, frame), v.position(frame))
        dist = mag(rel)
        rel_v = sub(iss.velocity(frame), v.velocity(frame))
        log(f"range {dist/1000:.2f} km")
        if dist < 2000:
            return True
        desired = scale(norm(rel), min(25.0, max(5.0, dist / 500.0)))
        burn_dv(pilot, sub(desired, rel_v), frame)
        pilot.v.control.throttle = 0
        pilot.sc.warp_to(pilot.sc.ut + clamp(dist / 40.0, 15, 120), 100000, 4)
    return False


def dock(pilot, iss):
    sc = pilot.sc
    deadline = time.monotonic() + 700
    last = 0.0
    target = None
    while time.monotonic() < deadline:
        v = our_vessel(sc)
        pilot.bind(v)
        v.control.rcs = True
        v.control.throttle = 0.0
        try:
            ports = [p for p in iss.parts.docking_ports if p.part.name == "dockingPort2" and p.state.name == "ready"]
        except Exception as error:
            log(f"ports unavailable {error}")
            time.sleep(1)
            continue
        if target is None:
            if not ports:
                log("no ready dockingPort2")
                return False
            frame0 = v.orbit.body.non_rotating_reference_frame
            target = max(ports, key=lambda p: mag(sub(p.position(frame0), iss.position(frame0))))
            log(f"port {target.part.title}")
        if target.state.name == "docked":
            log("docked")
            return True
        mine = next(p for p in v.parts.docking_ports if p.part.name == "dockingPort2")
        frame = v.orbit.body.non_rotating_reference_frame
        iss_pos = target.position(frame)
        iss_dir = norm(target.direction(frame))
        dist = mag(sub(iss_pos, mine.position(frame)))
        standoff = 25.0 if dist > 35 else (6.0 if dist > 10 else 0.5)
        desired = add(iss_pos, scale(iss_dir, standoff))
        error = sub(desired, mine.position(frame))
        rel_v = sub(v.velocity(frame), iss.velocity(frame))
        cmd = sub(scale(error, 0.1), scale(rel_v, 0.5))
        if mag(cmd) > 0.8:
            cmd = scale(norm(cmd), 0.8)
        aligned = pilot.point(scale(iss_dir, -1), frame)
        local = sc.transform_direction(cmd, frame, v.reference_frame)
        if aligned < 6:
            v.control.right = clamp(local[0])
            v.control.forward = clamp(local[1])
            v.control.up = clamp(-local[2])
        else:
            v.control.right = v.control.forward = v.control.up = 0
        now = time.monotonic()
        if now - last > 4:
            last = now
            log(f"dock {dist:.1f} m err {aligned:.1f}")
        time.sleep(0.05)
    return False


def transfer_and_undock(sc, pilot):
    v = our_vessel(sc)
    pod = next(p for p in v.parts.all if p.name.startswith("mk1-3pod"))
    for member in list(v.crew):
        if member.name in CREW:
            sc.transfer_crew(member, pod)
            log(f"moved {member.name}")
            time.sleep(0.4)
    time.sleep(1)
    for port in v.parts.docking_ports:
        if port.state.name != "docked":
            continue
        try:
            port.undock()
            log("undocked")
            return
        except Exception as error:
            log(f"undock failed {error}")
        for module in port.part.modules:
            for event in list(module.events):
                if any(k in event.lower() for k in ("undock", "分离", "脱离")):
                    module.trigger_event(event)
                    log(f"event {event}")
                    return


def drop_service(v):
    for part in v.parts.all:
        if "Decoupler" in part.name and part.decouple_stage == 0:
            for module in part.modules:
                events = list(module.events)
                if events:
                    module.trigger_event(events[0])
                    log(f"sep {events[0]}")
                    return


def land(pilot):
    v = our_vessel(pilot.sc)
    pilot.bind(v)
    frame = v.orbit.body.non_rotating_reference_frame
    mu = v.orbit.body.gravitational_parameter
    radius = v.orbit.radius
    r_peri = v.orbit.body.equatorial_radius + 55000.0
    a_t = 0.5 * (radius + r_peri)
    prograde, speed = horizontal(v, frame)
    v_trans = math.sqrt(max(1.0, mu * (2 / radius - 1 / a_t)))
    burn_dv(pilot, scale(prograde, v_trans - speed), frame)
    log(f"entry peri {v.orbit.periapsis_altitude:.0f}")
    dropped = False
    armed = False
    last = 0.0
    while True:
        v = our_vessel(pilot.sc)
        pilot.bind(v)
        flight = v.flight(v.orbit.body.reference_frame)
        alt, speed = flight.mean_altitude, flight.speed
        retro = scale(norm(v.velocity(v.orbit.body.non_rotating_reference_frame)), -1)
        pilot.point(retro, v.orbit.body.non_rotating_reference_frame)
        v.control.throttle = 0
        if not dropped and alt < 130000 and flight.vertical_speed < 0:
            drop_service(v)
            dropped = True
        if not armed and alt < 12000 and speed < 800:
            for chute in v.parts.parachutes:
                try:
                    chute.arm()
                except Exception:
                    pass
            armed = True
        if alt < 2500 and speed < 250:
            for chute in v.parts.parachutes:
                try:
                    chute.deploy()
                except Exception:
                    pass
        now = time.monotonic()
        if now - last > 5:
            last = now
            log(f"land alt {alt:.0f} spd {speed:.0f} vs {flight.vertical_speed:.0f} sit {v.situation.name} crew {[c.name for c in v.crew]}")
        if v.situation.name in ("landed", "splashed") and speed < 8:
            return True
        time.sleep(0.1)


def main():
    conn = connect()
    sc = conn.space_center
    pilot = Pilot(conn)
    vessel = our_vessel(sc)
    pilot.bind(vessel)
    log(f"{vessel.name} {vessel.situation.name} mass {vessel.mass:.0f}")
    if vessel.situation.name == "pre_launch" or (
        vessel.situation.name in ("flying", "sub_orbital") and vessel.mass > 50000 and vessel.orbit.apoapsis_altitude < 250000
    ):
        sc.physics_warp_factor = 0
        if not ascent(pilot):
            return 1
    else:
        log("resume in flight")
        vessel.control.throttle = 0.0
        if vessel.orbit.periapsis_altitude < 180000:
            frame = vessel.orbit.body.non_rotating_reference_frame
            while vessel.orbit.periapsis_altitude < 170000 and vessel.orbit.apoapsis_altitude < 500000:
                vessel = our_vessel(sc)
                pilot.bind(vessel)
                prograde = norm(vessel.velocity(frame))
                pilot.point(prograde, frame)
                nose = sc.transform_direction((0.0, 1.0, 0.0), vessel.reference_frame, frame)
                aligned = dot(norm(nose), prograde)
                need = 170000 - vessel.orbit.periapsis_altitude
                emergency = vessel.orbit.periapsis_altitude < 120000
                near_apo = vessel.orbit.time_to_apoapsis < 80 or emergency
                vessel.control.throttle = clamp(need / 15000.0, 0.08, 1.0) if aligned > 0.97 and near_apo else 0.0
                if vessel.orbit.apoapsis_altitude > 260000 and vessel.orbit.time_to_apoapsis > vessel.orbit.period * 0.5:
                    vessel.control.throttle = 0.0
                log(f"circ apo {vessel.orbit.apoapsis_altitude:.0f} peri {vessel.orbit.periapsis_altitude:.0f} spd {vessel.flight(vessel.orbit.body.reference_frame).speed:.0f}")
                time.sleep(2)
            vessel.control.throttle = 0.0
            log("resume circular")
    vessel = our_vessel(sc)
    pilot.bind(vessel)
    for panel in vessel.parts.solar_panels:
        try:
            panel.deployed = True
        except Exception:
            pass
    iss = iss_of(sc)
    match_plane(pilot, iss)
    vessel = our_vessel(sc)
    if abs(vessel.orbit.periapsis_altitude - CIRC_ALT) > 20000 or abs(vessel.orbit.apoapsis_altitude - CIRC_ALT) > 20000:
        raise_peri(pilot, CIRC_ALT)
    phase_and_transfer(pilot, iss)
    if not dock(pilot, iss):
        return 2
    time.sleep(2)
    transfer_and_undock(sc, pilot)
    time.sleep(2)
    vessel = our_vessel(sc)
    log(f"crew now {[c.name for c in vessel.crew]}")
    land(pilot)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
