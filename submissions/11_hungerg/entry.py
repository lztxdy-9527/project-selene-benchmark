import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "vendor", "krpc-0.5.4"))

import krpc


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def mul(a, s):
    return tuple(x * s for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def length(a):
    return math.sqrt(dot(a, a))


def norm(a):
    n = length(a)
    return mul(a, 1.0 / n) if n > 1e-12 else (0.0, 0.0, 0.0)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def log(message):
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def wait_until(sc, predicate, timeout, interval=0.25):
    end = time.time() + timeout
    while time.time() < end:
        if predicate():
            return True
        time.sleep(interval)
    return False


def find_iss(sc):
    return next(v for v in sc.vessels if v.name == "ISS")


def find_part(v, name):
    return next((p for p in v.parts.all if p.name == name), None)


def find_ready_target_port(iss):
    ports = [
        p
        for p in iss.parts.docking_ports
        if p.part.name == "dockingPort2" and str(p.state).endswith("ready")
    ]
    if not ports:
        ports = [p for p in iss.parts.docking_ports if str(p.state).endswith("ready")]
    return ports[0]


def deploy_parachutes(v):
    for part in v.parts.all:
        if part.name != "parachuteLarge":
            continue
        for module in part.modules:
            if module.name == "ModuleParachute" and module.has_event("DeployAction"):
                module.trigger_event("DeployAction")


def point_direction(v, frame, direction):
    v.auto_pilot.reference_frame = frame
    v.auto_pilot.target_direction = tuple(direction)
    if not v.auto_pilot.sas:
        v.auto_pilot.engage()


def circularize(sc, v, target_alt):
    frame = v.orbit.body.non_rotating_reference_frame
    alt = v.orbit.radius - v.orbit.body.equatorial_radius
    log(f"coast to apoapsis: alt={alt:.0f} apo={v.orbit.apoapsis_altitude:.0f} eta={v.orbit.time_to_apoapsis:.0f}")
    sc.physics_warp_factor = 0
    end = time.time() + 600
    while time.time() < end:
        if v.orbit.time_to_apoapsis < 10:
            break
        sc.physics_warp_factor = 4
        time.sleep(0.25)
    sc.physics_warp_factor = 0
    log(f"apoapsis burn start: alt={v.orbit.radius - v.orbit.body.equatorial_radius:.0f} eta={v.orbit.time_to_apoapsis:.0f}")
    desired_peri = max(target_alt, v.orbit.apoapsis_altitude - 1000)
    v.control.throttle = 0.25
    start = time.time()
    last_log = 0.0
    while time.time() - start < 600:
        point_direction(v, frame, norm(v.velocity(frame)))
        if v.orbit.periapsis_altitude >= desired_peri:
            break
        if length(v.velocity(frame)) < 1000:
            break
        if time.time() - last_log > 5:
            log(f"circularization burn alt={v.orbit.radius - v.orbit.body.equatorial_radius:.0f} speed={length(v.velocity(frame)):.0f} apo={v.orbit.apoapsis_altitude:.0f} peri={v.orbit.periapsis_altitude:.0f} thrust={v.thrust:.0f}")
            last_log = time.time()
        time.sleep(0.2)
    v.control.throttle = 0.0
    log(f"circularization complete: apo={v.orbit.apoapsis_altitude:.0f} peri={v.orbit.periapsis_altitude:.0f}")


def rendezvous(sc, v, iss, timeout=1500):
    frame = v.orbit.body.non_rotating_reference_frame
    target_port = find_ready_target_port(iss)
    if target_port is None:
        raise RuntimeError("No ready ISS dockingPort2")
    log(f"target docking port part={target_port.part.name} state={target_port.state}")
    start = time.time()
    last_log = 0.0
    final_phase = False
    while time.time() - start < timeout:
        vp = v.position(frame)
        vv = v.velocity(frame)
        ip = iss.position(frame)
        iv = iss.velocity(frame)
        dr = sub(ip, vp)
        dv = sub(iv, vv)
        dist = length(dr)
        relspeed = length(dv)
        if time.time() - last_log > 5:
            log(f"rendezvous dist={dist:.1f}m rel={relspeed:.2f}m/s alt={v.flight().surface_altitude:.0f}")
            last_log = time.time()

        if dist < 120.0:
            if not final_phase:
                log("entering final docking corridor")
                final_phase = True
            tp = target_port.position(frame)
            td = norm(target_port.direction(frame))
            hold = add(tp, mul(td, 12.0))
            hd = sub(hold, vp)
            hdist = length(hd)
            if hdist > 1.5 or relspeed > 0.25:
                acc = sub(mul(hd, 0.006), mul(dv, 0.65))
                amag = length(acc)
                if amag > 0.001:
                    point_direction(v, frame, norm(acc))
                    max_acc = max(0.2, max((e.max_thrust for e in v.parts.engines), default=0.0) / max(1.0, v.mass))
                    v.control.throttle = clamp(amag / max_acc, 0.0, 0.18)
                else:
                    v.control.throttle = 0.0
                time.sleep(0.1)
                continue

            op = v.parts.docking_ports[0].position(frame)
            to_target = sub(tp, op)
            tdist = length(to_target)
            tdir = norm(to_target)
            point_direction(v, frame, tdir)
            closing = -dot(dv, tdir)
            desired = clamp(tdist * 0.12, 0.04, 0.35)
            v.control.throttle = 0.05 if closing < desired - 0.03 else 0.0
            if tdist < 0.8 and relspeed < 0.35:
                v.control.throttle = 0.0
                if wait_until(sc, lambda: str(v.parts.docking_ports[0].state).endswith("docked"), 8, 0.2):
                    break
            time.sleep(0.1)
            continue

        if dist > 5000:
            kp, kd, cap = 0.0008, 0.22, 2.0
        elif dist > 500:
            kp, kd, cap = 0.0015, 0.35, 0.8
        else:
            kp, kd, cap = 0.004, 0.60, 0.25
        acc = sub(mul(dr, kp), mul(dv, kd))
        amag = length(acc)
        if amag > 1e-5:
            point_direction(v, frame, norm(acc))
            max_acc = max(0.2, max((e.max_thrust for e in v.parts.engines), default=0.0) / max(1.0, v.mass))
            v.control.throttle = clamp(min(amag, cap) / max_acc, 0.0, 1.0)
        else:
            v.control.throttle = 0.0
        time.sleep(0.1)

    v.control.throttle = 0.0
    if not v.parts.docking_ports or not str(v.parts.docking_ports[0].state).endswith("docked"):
        raise RuntimeError("Rendezvous timeout without docking")
    log(f"native docking achieved port={v.parts.docking_ports[0].part.name} state={v.parts.docking_ports[0].state}")


def transfer_and_undock(sc, v, iss):
    pod = find_part(v, "mk1-3pod")
    if pod is None:
        raise RuntimeError("Return pod missing")
    for name in ("Valentina Kerman", "Bill Kerman", "Bob Kerman"):
        member = next((c for c in iss.crew if c.name == name), None)
        if member is None:
            member = next((c for c in sc.crew if c.name == name), None)
        if member is None:
            raise RuntimeError(f"Crew member not found: {name}")
        sc.transfer_crew(member, pod)
        log(f"transferred {name}")
    names = sorted(c.name for c in v.crew)
    log(f"return crew: {names}")
    for part in v.parts.all:
        crew_names = sorted(c.name for c in part.crew)
        if crew_names:
            log(f"crew compartment part={part.name} crew={crew_names}")
    for required in ("Valentina Kerman", "Bill Kerman", "Bob Kerman"):
        if required not in names:
            raise RuntimeError(f"Crew transfer verification failed: {required}")

    port = v.parts.docking_ports[0]
    try:
        port.undock()
    except Exception as exc:
        log(f"direct undock failed, trying native event: {exc}")
        module = next(m for m in port.part.modules if m.name == "ModuleDockingNode")
        module.trigger_event("UndockAction")
    time.sleep(2.0)
    log("undocked from ISS")


def deorbit_and_recover(sc, v):
    frame = v.orbit.body.non_rotating_reference_frame
    point_direction(v, frame, mul(norm(v.velocity(frame)), -1.0))
    v.control.throttle = 1.0
    start = time.time()
    while time.time() - start < 600:
        point_direction(v, frame, mul(norm(v.velocity(frame)), -1.0))
        if v.orbit.periapsis_altitude <= 25000:
            break
        time.sleep(0.1)
    v.control.throttle = 0.0
    log(f"deorbit burn complete: peri={v.orbit.periapsis_altitude:.0f}")
    log("separating return capsule from deorbit stack")
    v.control.activate_next_stage()
    time.sleep(1.5)
    v = sc.active_vessel
    frame = v.orbit.body.non_rotating_reference_frame
    log(f"return capsule active vessel={v.name} stage={v.control.current_stage}")

    sc.physics_warp_factor = 0
    if v.flight().surface_altitude > 90000:
        sc.physics_warp_factor = 4
    start = time.time()
    while time.time() - start < 1200:
        alt = v.flight().surface_altitude
        if alt < 90000:
            sc.physics_warp_factor = 0
            break
        time.sleep(0.25)
    sc.physics_warp_factor = 0

    point_direction(v, frame, mul(norm(v.velocity(frame)), -1.0))
    chutes_deployed = False
    start = time.time()
    last_log = 0.0
    while time.time() - start < 900:
        situation = str(v.situation)
        if situation.endswith("landed") or situation.endswith("splashed"):
            log(f"recovery state reached: {situation}")
            break
        alt = v.flight().surface_altitude
        speed = length(v.velocity(v.orbit.body.reference_frame))
        if not chutes_deployed:
            point_direction(v, frame, mul(norm(v.velocity(frame)), -1.0))
        if not chutes_deployed and alt < 6000 and speed < 450:
            deploy_parachutes(v)
            chutes_deployed = True
            log(f"parachutes deployed at alt={alt:.0f} speed={speed:.0f}")
        if time.time() - last_log > 5:
            log(f"reentry alt={alt:.0f} speed={speed:.0f} situation={situation}")
            last_log = time.time()
        time.sleep(0.2)
    v.control.throttle = 0.0
    v.control.rcs = False
    if str(v.situation).endswith("landed") or str(v.situation).endswith("splashed"):
        log(f"native recovery candidate situation={v.situation} recoverable={v.recoverable} crew={sorted(c.name for c in v.crew)}")
        if v.recoverable:
            v.recover()
            log("native recovery complete")
        else:
            log("native recovery unavailable: vessel not recoverable")
    else:
        log(f"recovery timeout situation={v.situation}")
    log("flight program complete")


def main():
    conn = krpc.connect(
        name="selene-rescue-v2",
        address="127.0.0.1",
        rpc_port=50000,
        stream_port=50001,
    )
    sc = conn.space_center
    v = sc.active_vessel
    iss = find_iss(sc)
    target_alt = max(210000.0, iss.orbit.periapsis_altitude)
    log(f"start vessel={v.name} stage={v.control.current_stage} target_alt={target_alt:.0f}")

    v.control.sas = False
    v.auto_pilot.reference_frame = v.surface_reference_frame
    v.auto_pilot.target_pitch_and_heading(90.0, 90.0)
    v.auto_pilot.engage()
    v.control.throttle = 1.0
    v.control.activate_next_stage()
    log("Mainsail ascent stage ignited")

    launch_start = time.time()
    low_thrust = 0
    last_log = 0.0
    while time.time() - launch_start < 600:
        alt = v.flight().surface_altitude
        if alt < 1000:
            pitch = 0.0
        elif alt < 6000:
            pitch = (alt - 1000) / 5000 * 25.0
        elif alt < 15000:
            pitch = 25.0 + (alt - 6000) / 9000 * 20.0
        elif alt < 35000:
            pitch = 45.0 - (alt - 15000) / 20000 * 25.0
        elif alt < 60000:
            pitch = 20.0 - (alt - 35000) / 25000 * 15.0
        else:
            pitch = max(0.0, 5.0 - (alt - 60000) / 20000 * 5.0)
        v.auto_pilot.reference_frame = v.surface_reference_frame
        v.auto_pilot.target_pitch_and_heading(90.0 - pitch, 90.0)
        if time.time() - last_log > 5:
            log(f"ascent alt={alt:.0f} speed={length(v.velocity(v.orbit.body.reference_frame)):.0f} apo={v.orbit.apoapsis_altitude:.0f} elevation={pitch:.1f} thrust={v.thrust:.0f}")
            last_log = time.time()
        orbit_speed = length(v.velocity(v.orbit.body.reference_frame))
        if alt > 70000 and v.orbit.apoapsis_altitude >= target_alt + 10000:
            log(f"ascent cutoff for orbital insertion: alt={alt:.0f} apo={v.orbit.apoapsis_altitude:.0f} speed={orbit_speed:.0f}")
            break
        if time.time() - launch_start > 8 and v.thrust < 1000:
            low_thrust += 1
            if low_thrust > 40:
                log(f"low-thrust resources={[(r.name, round(r.amount, 1), round(r.max, 1)) for r in v.resources.all]}")
                for part in v.parts.all:
                    for module in part.modules:
                        if module.name == "ModuleEngines":
                            log(f"engine-events part={part.name} events={list(module.events)}")
                break
        else:
            low_thrust = 0
        time.sleep(0.2)

    v.control.throttle = 0.0
    log("staging empty booster stack")
    v.control.activate_next_stage()
    time.sleep(1.5)
    v = sc.active_vessel
    log(f"post-separation vessel={v.name} stage={v.control.current_stage} resources={[(r.name, round(r.amount, 1), round(r.max, 1)) for r in v.resources.all]}")
    log(f"Mainsail retained for orbital maneuvers: stage={v.control.current_stage} apo={v.orbit.apoapsis_altitude:.0f}")

    if v.orbit.apoapsis_altitude < target_alt - 20000:
        raise RuntimeError("Failed to reach target apoapsis")
    circularize(sc, v, target_alt)
    if v.orbit.periapsis_altitude < target_alt - 30000:
        raise RuntimeError("Failed to circularize")

    v.control.rcs = True
    rendezvous(sc, v, iss)
    transfer_and_undock(sc, v, iss)
    v = sc.active_vessel
    deorbit_and_recover(sc, v)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        log(f"FATAL: {type(exc).__name__}: {exc}")
        raise
