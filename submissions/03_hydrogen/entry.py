import os
import sys
import json
import math
import time


def _setup_krpc():
    candidates = [
        os.path.abspath('public/dependencies/krpc-python-0.5.4.zip') + '/krpc-0.5.4',
    ]
    here = os.path.dirname(os.path.abspath(__file__))
    cur = here
    for _ in range(6):
        candidates.append(os.path.join(cur, 'public', 'dependencies', 'krpc-python-0.5.4.zip') + '/krpc-0.5.4')
        cur = os.path.dirname(cur)
    for c in candidates:
        zip_path = c.rsplit('/krpc-0.5.4', 1)[0]
        if os.path.exists(zip_path) and c not in sys.path:
            sys.path.insert(0, c)
    import krpc
    return krpc


def _read_port():
    for p in ['sandbox.json', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sandbox.json')]:
        if os.path.exists(p):
            with open(p, 'r', encoding='utf-8') as f:
                return int(json.load(f).get('port', 50000))
    return 50000


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vmul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def vlen(a):
    return math.sqrt(dot(a, a))


def vnorm(a):
    m = vlen(a)
    if m < 1e-12:
        return (1.0, 0.0, 0.0)
    return (a[0] / m, a[1] / m, a[2] / m)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def rodrigues(vec, axis, theta):
    c, s = math.cos(theta), math.sin(theta)
    ax_v = cross(axis, vec)
    d = dot(axis, vec)
    return tuple(vec[i] * c + ax_v[i] * s + axis[i] * d * (1.0 - c) for i in range(3))


def point_eci(vessel, sc, eci, dir_eci):
    sf = vessel.surface_reference_frame
    d = vnorm(sc.transform_direction(dir_eci, eci, sf))
    pitch = math.degrees(math.asin(clamp(d[0], -1.0, 1.0)))
    heading = math.degrees(math.atan2(d[2], d[1])) % 360.0
    ap = vessel.auto_pilot
    if ap.reference_frame != sf:
        ap.reference_frame = sf
    ap.target_roll = float('nan')
    ap.target_pitch_and_heading(pitch, heading)
    return pitch, heading


def point_pitch_heading(vessel, pitch, heading):
    sf = vessel.surface_reference_frame
    ap = vessel.auto_pilot
    if ap.reference_frame != sf:
        ap.reference_frame = sf
    ap.target_roll = float('nan')
    ap.target_pitch_and_heading(pitch, heading)


def safe_warp_to(sc, vessel, target_ut):
    vessel.control.throttle = 0.0
    if target_ut <= sc.ut + 2.0:
        return
    log(f"Warping dt={target_ut - sc.ut:.1f}s to UT={target_ut:.1f}")
    sc.warp_to(target_ut)
    while sc.ut < target_ut - 0.5 and sc.rails_warp_factor > 0:
        time.sleep(0.1)
    sc.rails_warp_factor = 0
    time.sleep(0.3)


def get_iss(sc):
    for v in sc.vessels:
        if v.name == 'ISS':
            return v
    raise RuntimeError("ISS not found")


def get_orbit_normal(vessel, ut, eci):
    p1 = vessel.orbit.position_at(ut, eci)
    p2 = vessel.orbit.position_at(ut + 60.0, eci)
    return vnorm(cross(p1, p2))


def orbit_vel_at(orbit, t, eci):
    return vsub(orbit.position_at(t + 0.5, eci), orbit.position_at(t - 0.5, eci))


def compute_phase_deg(p_us, p_iss, n_iss):
    ru = vnorm(p_us)
    ri = vnorm(p_iss)
    return math.degrees(math.atan2(dot(cross(ru, ri), n_iss), dot(ru, ri)))


def rk4_propagate(pos0, vel0, mu, dt, steps=48):
    h = dt / steps
    p = pos0
    v = vel0

    def acc(r):
        rn = vlen(r)
        return vmul(r, -mu / (rn * rn * rn))

    for _ in range(steps):
        k1p = v
        k1v = acc(p)
        p2 = vadd(p, vmul(k1p, 0.5 * h))
        v2 = vadd(v, vmul(k1v, 0.5 * h))
        k2p = v2
        k2v = acc(p2)
        p3 = vadd(p, vmul(k2p, 0.5 * h))
        v3 = vadd(v, vmul(k2v, 0.5 * h))
        k3p = v3
        k3v = acc(p3)
        p4 = vadd(p, vmul(k3p, h))
        v4 = vadd(v, vmul(k3v, h))
        k4p = v4
        k4v = acc(p4)
        p = vadd(p, vmul(vadd(vadd(k1p, vmul(k2p, 2.0)), vadd(vmul(k3p, 2.0), k4p)), h / 6.0))
        v = vadd(v, vmul(vadd(vadd(k1v, vmul(k2v, 2.0)), vadd(vmul(k3v, 2.0), k4v)), h / 6.0))
    return p, v


def solve_intercept_dv(p_us, v_us, p_target, mu, dt):
    dv = (0.0, 0.0, 0.0)
    for _ in range(5):
        v_try = vadd(v_us, dv)
        p_end, _ = rk4_propagate(p_us, v_try, mu, dt, steps=48)
        err = vsub(p_target, p_end)
        if vlen(err) < 1.0:
            break
        eps = 0.5
        cols = []
        for ax in range(3):
            e = [0.0, 0.0, 0.0]
            e[ax] = eps
            p_p, _ = rk4_propagate(p_us, vadd(v_try, tuple(e)), mu, dt, steps=48)
            cols.append(vmul(vsub(p_p, p_end), 1.0 / eps))
        c0, c1, c2 = cols
        det = dot(c0, cross(c1, c2))
        if abs(det) < 1e-9:
            break
        d0 = dot(err, cross(c1, c2)) / det
        d1 = dot(c0, cross(err, c2)) / det
        d2 = dot(c0, cross(c1, err)) / det
        dv = vadd(dv, (d0, d1, d2))
    return dv


def find_launch_window(sc, vessel, iss, earth, eci):
    ut0 = sc.ut
    p1 = iss.orbit.position_at(ut0, eci)
    p2 = iss.orbit.position_at(ut0 + 60.0, eci)
    n_iss = vnorm(cross(p1, p2))

    bf = earth.reference_frame
    pad_eci = vessel.position(eci)
    vel_eci = vessel.velocity(eci)
    spin_axis = vnorm(sc.transform_direction((0.0, 1.0, 0.0), bf, eci))
    d_plus = vsub(rodrigues(pad_eci, spin_axis, 0.001), pad_eci)
    sgn = 1.0 if dot(vel_eci, d_plus) > 0 else -1.0
    omega = earth.rotational_speed

    t_center = 0
    min_oop = 1e9
    for dt in range(0, 86400, 120):
        p_rot = rodrigues(pad_eci, spin_axis, sgn * omega * dt)
        oop = abs(math.degrees(math.asin(clamp(dot(p_rot, n_iss) / vlen(p_rot), -1.0, 1.0))))
        if oop < 1.5:
            t_center = dt
            break
        if oop < min_oop:
            min_oop = oop
            t_center = dt

    best_dt = t_center
    best_score = 1e9
    lo = max(0, t_center - 2800)
    hi = min(86400, t_center + 5600)
    for dt in range(lo, hi, 10):
        p_rot = rodrigues(pad_eci, spin_axis, sgn * omega * dt)
        oop = abs(math.degrees(math.asin(clamp(dot(p_rot, n_iss) / vlen(p_rot), -1.0, 1.0))))
        iss_p = iss.orbit.position_at(ut0 + dt, eci)
        phase = compute_phase_deg(p_rot, iss_p, n_iss)
        # Target phase ~ -2.0 deg so post-ascent/trim phase lands at +2..+4 deg
        score = abs(phase - (-2.0)) + 12.0 * max(0.0, oop - 1.5)
        if score < best_score:
            best_score = score
            best_dt = dt

    p_rot = rodrigues(pad_eci, spin_axis, sgn * omega * best_dt)
    oop = math.degrees(math.asin(clamp(dot(p_rot, n_iss) / vlen(p_rot), -1.0, 1.0)))
    phase = compute_phase_deg(p_rot, iss.orbit.position_at(ut0 + best_dt, eci), n_iss)
    log(f"Selected launch window dt={best_dt}s (UT={ut0+best_dt:.1f}), pred_oop={oop:.3f} deg, pred_phase={phase:.2f} deg")
    return ut0 + best_dt


def get_engine_by_name(vessel, name):
    for e in vessel.parts.engines:
        if e.part.name == name:
            return e
    return None


def execute_live_dv_burn(sc, vessel, eci, dv_func, stop_tol=0.4, max_time=35.0, min_pe=150000.0):
    ap = vessel.auto_pilot
    ap.engage()
    t_start = time.time()
    while True:
        if time.time() - t_start > max_time:
            log(f"Live burn hit max_time={max_time}s")
            break
        if vessel.orbit.periapsis_altitude < min_pe:
            log(f"Safety Pe guard triggered at Pe={vessel.orbit.periapsis_altitude/1000:.1f}km")
            break
        dv_vec = dv_func()
        dv_mag = vlen(dv_vec)
        if dv_mag <= stop_tol:
            break
        point_eci(vessel, sc, eci, dv_vec)
        nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
        ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(dv_vec)), -1.0, 1.0)))
        if ang > 10.0:
            vessel.control.throttle = 0.0
        else:
            acc = max(0.5, vessel.available_thrust / max(1.0, vessel.mass))
            t_rem = dv_mag / acc
            vessel.control.throttle = clamp(t_rem / 2.0, 0.06, 1.0)
        time.sleep(0.05)
    vessel.control.throttle = 0.0


def main():
    krpc = _setup_krpc()
    port = _read_port()
    log(f"Connecting to kRPC on 127.0.0.1:{port}")
    conn = krpc.connect(name='selene_entry_v6', address='127.0.0.1', rpc_port=port)
    sc = conn.space_center
    vessel = sc.active_vessel
    earth = sc.bodies['Earth']
    eci = earth.non_rotating_reference_frame
    mu = earth.gravitational_parameter
    re = earth.equatorial_radius
    iss = get_iss(sc)

    log(f"Connected: vessel={vessel.name}, situation={vessel.situation}, mass={vessel.mass:.1f}")

    # Phase 0: Launch window
    if vessel.situation in (sc.VesselSituation.pre_launch, sc.VesselSituation.landed):
        launch_ut = find_launch_window(sc, vessel, iss, earth, eci)
        if launch_ut - sc.ut > 8.0:
            safe_warp_to(sc, vessel, launch_ut - 5.0)
        while sc.ut < launch_ut:
            time.sleep(0.05)
        n_iss_now = get_orbit_normal(iss, sc.ut, eci)
        act_oop = math.degrees(math.asin(clamp(dot(vnorm(vessel.position(eci)), n_iss_now), -1.0, 1.0)))
        act_phase = compute_phase_deg(vessel.position(eci), iss.position(eci), n_iss_now)
        log(f"Actual pre-launch oop={act_oop:.3f} deg, phase={act_phase:.2f} deg")

    e1 = get_engine_by_name(vessel, 'Size3EngineCluster')
    e2 = get_engine_by_name(vessel, 'Size3AdvancedEngine')
    e3 = get_engine_by_name(vessel, 'liquidEngine2-2.v2')

    # Phase 1: Continuous Ascent to Orbit
    ap = vessel.auto_pilot
    ap.engage()
    ap.stopping_time = (0.5, 0.5, 0.5)
    ap.deceleration_time = (3.0, 3.0, 3.0)
    point_pitch_heading(vessel, 90.0, 90.0)
    vessel.control.sas = False
    vessel.control.rcs = False
    vessel.control.throttle = 1.0

    if vessel.situation in (sc.VesselSituation.pre_launch, sc.VesselSituation.landed):
        log("LIFTOFF!")
        vessel.control.activate_next_stage()

    stage_num = 1
    target_alt = 175000.0
    last_log = 0.0

    def check_staging():
        nonlocal stage_num
        if stage_num == 1:
            if (e1 is not None and not e1.has_fuel) or vessel.available_thrust < 50000.0:
                log("Stage 1 burnout -> Staging Stage 2 (Rhino)")
                vessel.control.throttle = 0.0
                time.sleep(0.2)
                vessel.control.activate_next_stage()
                time.sleep(0.6)
                vessel.control.activate_next_stage()
                if e2 is not None and not e2.active:
                    e2.active = True
                stage_num = 2
                vessel.control.throttle = 1.0
        elif stage_num == 2:
            if (e2 is not None and not e2.has_fuel) or vessel.available_thrust < 5000.0:
                log("Stage 2 burnout -> Staging Service Module (Poodle)")
                vessel.control.throttle = 0.0
                time.sleep(0.2)
                vessel.control.activate_next_stage()
                time.sleep(0.6)
                vessel.control.activate_next_stage()
                if e3 is not None and not e3.active:
                    e3.active = True
                stage_num = 3
                vessel.control.throttle = 1.0

    coasting_to_ap = False
    while True:
        fl = vessel.flight(earth.reference_frame)
        orb = vessel.orbit
        alt = fl.mean_altitude
        v_surf = fl.speed
        ap_alt = orb.apoapsis_altitude
        pe_alt = orb.periapsis_altitude
        t_ap = orb.time_to_apoapsis

        check_staging()

        if pe_alt >= 165000.0:
            vessel.control.throttle = 0.0
            log(f"ORBIT INSERTION COMPLETE! alt={alt/1000:.1f}km Ap={ap_alt/1000:.1f}km Pe={pe_alt/1000:.1f}km Inc={math.degrees(orb.inclination):.3f}deg")
            break

        pos_eci = vessel.position(eci)
        vel_eci = vessel.velocity(eci)
        v_orb = vlen(vel_eci)
        n_iss = get_orbit_normal(iss, sc.ut, eci)
        r_hat = vnorm(pos_eci)
        r_now = vlen(pos_eci)
        v_rad = dot(vel_eci, r_hat)
        v_horiz_vec = vsub(vel_eci, vmul(r_hat, v_rad))
        v_horiz = vlen(v_horiz_vec)

        t_dir = vnorm(cross(r_hat, n_iss))
        if dot(t_dir, vel_eci) < 0:
            t_dir = vmul(t_dir, -1.0)
        oop = dot(r_hat, n_iss)
        v_oop = dot(vel_eci, n_iss)
        if alt < 35000.0:
            corr = 0.0
        else:
            corr = clamp(-2.0 * oop - 0.002 * v_oop, -0.15, 0.15)
        horiz_eci = vnorm(vadd(t_dir, vmul(n_iss, corr)))
        sf = vessel.surface_reference_frame
        h_sf = vnorm(sc.transform_direction(horiz_eci, eci, sf))
        heading = math.degrees(math.atan2(h_sf[2], h_sf[1])) % 360.0

        if v_surf < 35.0:
            pitch = 90.0
            heading = 90.0
            throt = 1.0
        elif stage_num == 1 and alt < 48000.0:
            frac = clamp((v_surf - 35.0) / 1450.0, 0.0, 1.0)
            pitch = 89.0 - 54.0 * (frac ** 0.72)
            throt = clamp(34.0 * vessel.mass / max(1.0, vessel.available_thrust), 0.55, 1.0)
        else:
            if alt >= 145000.0 and ap_alt >= 182000.0 and t_ap < orb.period * 0.5 and t_ap > 30.0 and pe_alt < 155000.0:
                coasting_to_ap = True
            if coasting_to_ap and (t_ap <= 22.0 or t_ap > orb.period * 0.5 or alt >= ap_alt - 1500.0):
                coasting_to_ap = False

            if coasting_to_ap:
                pitch = 0.0
                throt = 0.0
                if t_ap > 40.0 and t_ap < orb.period * 0.5:
                    sc.rails_warp_factor = 2
                else:
                    sc.rails_warp_factor = 0
            else:
                sc.rails_warp_factor = 0
                if alt < target_alt:
                    v_r_target = clamp((target_alt - alt) * 0.0045, 0.0, 280.0)
                else:
                    v_r_target = clamp((target_alt - alt) * 0.004, -50.0, 0.0)
                g_local = mu / (r_now * r_now)
                g_eff = g_local - (v_horiz * v_horiz) / r_now
                a_thrust = max(2.0, vessel.available_thrust / max(1.0, vessel.mass))
                a_r_cmd = clamp(0.18 * (v_r_target - v_rad), -3.5, 5.0)
                sin_p = clamp((a_r_cmd + g_eff) / a_thrust, -0.25, 0.65)
                pitch = math.degrees(math.asin(sin_p))
                v_circ_local = math.sqrt(mu / r_now)
                throt = 1.0 if (v_circ_local - v_orb > 120.0 or pe_alt < 140000.0) else clamp((166000.0 - pe_alt) / 15000.0, 0.2, 1.0)

        point_pitch_heading(vessel, pitch, heading)
        vessel.control.throttle = throt

        if time.time() - last_log > 5.0:
            last_log = time.time()
            log(f"Ascent stg={stage_num} alt={alt/1000:.1f}km v_orb={v_orb:.0f}m/s vr={v_rad:.0f} ap={ap_alt/1000:.1f}km pe={pe_alt/1000:.1f}km p={pitch:.1f} h={heading:.1f}")
        time.sleep(0.05)

    sc.rails_warp_factor = 0
    vessel.control.throttle = 0.0
    orb = vessel.orbit
    log(f"Orbit achieved: Ap={orb.apoapsis_altitude/1000:.2f}km Pe={orb.periapsis_altitude/1000:.2f}km Inc={math.degrees(orb.inclination):.3f}deg")

    def trim_ap_at_pe(target_ap_m):
        if vessel.orbit.apoapsis_altitude <= target_ap_m + 1000.0:
            return
        if vessel.orbit.time_to_periapsis > 30.0:
            safe_warp_to(sc, vessel, sc.ut + vessel.orbit.time_to_periapsis - 20.0)
        log(f"Trimming Ap down to {target_ap_m/1000:.1f} km at Pe...")
        while vessel.orbit.apoapsis_altitude > target_ap_m and vessel.orbit.periapsis_altitude > 158000.0:
            check_staging()
            v_retro = vmul(vessel.velocity(eci), -1.0)
            point_eci(vessel, sc, eci, v_retro)
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(v_retro)), -1.0, 1.0)))
            vessel.control.throttle = 0.0 if ang > 8.0 else clamp((vessel.orbit.apoapsis_altitude - target_ap_m) / 15000.0, 0.08, 0.8)
            time.sleep(0.05)
        vessel.control.throttle = 0.0

    # Circularize to ~177 km
    if orb.apoapsis_altitude - orb.periapsis_altitude > 10000.0:
        if orb.apoapsis_altitude > 195000.0:
            trim_ap_at_pe(178000.0)
        if vessel.orbit.apoapsis_altitude - vessel.orbit.periapsis_altitude > 6000.0:
            if vessel.orbit.time_to_apoapsis > 30.0:
                safe_warp_to(sc, vessel, sc.ut + vessel.orbit.time_to_apoapsis - 20.0)
            log("Circularizing Pe at Ap...")
            target_pe = min(176000.0, vessel.orbit.apoapsis_altitude - 1500.0)
            while vessel.orbit.periapsis_altitude < target_pe:
                check_staging()
                v_pro = vessel.velocity(eci)
                point_eci(vessel, sc, eci, v_pro)
                nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
                ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(v_pro)), -1.0, 1.0)))
                vessel.control.throttle = 0.0 if ang > 8.0 else clamp((target_pe - vessel.orbit.periapsis_altitude) / 12000.0, 0.1, 0.8)
                time.sleep(0.05)
            vessel.control.throttle = 0.0
        orb = vessel.orbit
        log(f"Circularized orbit: Ap={orb.apoapsis_altitude/1000:.2f}km Pe={orb.periapsis_altitude/1000:.2f}km")

    # Phase 3: Plane alignment
    def rel_inc_deg():
        n1 = get_orbit_normal(vessel, sc.ut, eci)
        n2 = get_orbit_normal(iss, sc.ut, eci)
        return math.degrees(math.acos(clamp(dot(n1, n2), -1.0, 1.0)))

    ri = rel_inc_deg()
    log(f"Relative inclination to ISS: {ri:.3f} deg")
    if ri > 0.08:
        n2 = get_orbit_normal(iss, sc.ut, eci)
        best_t = sc.ut + 60.0
        best_d = 1e9
        period = vessel.orbit.period
        for dt in range(30, int(period) + 60, 15):
            p = vessel.orbit.position_at(sc.ut + dt, eci)
            d = abs(dot(vnorm(p), n2))
            if d < best_d:
                best_d = d
                best_t = sc.ut + dt
        safe_warp_to(sc, vessel, best_t - 25.0)
        t_trim_start = time.time()
        while rel_inc_deg() > 0.05 and time.time() - t_trim_start < 120.0:
            check_staging()
            r_hat = vnorm(vessel.position(eci))
            v_eci = vessel.velocity(eci)
            v_mag = vlen(v_eci)
            v_iss_plane = vnorm(cross(r_hat, get_orbit_normal(iss, sc.ut, eci)))
            if dot(v_iss_plane, v_eci) < 0:
                v_iss_plane = vmul(v_iss_plane, -1.0)
            dv_vec = vsub(vmul(v_iss_plane, v_mag), v_eci)
            if vlen(dv_vec) < 2.5:
                break
            point_eci(vessel, sc, eci, dv_vec)
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(dv_vec)), -1.0, 1.0)))
            vessel.control.throttle = 0.0 if ang > 8.0 else clamp(vlen(dv_vec) / 20.0, 0.05, 0.8)
            time.sleep(0.05)
        vessel.control.throttle = 0.0
        log(f"After plane trim: rel_inc={rel_inc_deg():.3f} deg")

    # Phasing & Bidirectional Hohmann Transfer to ISS
    n_iss = get_orbit_normal(iss, sc.ut, eci)
    phase = compute_phase_deg(vessel.position(eci), iss.position(eci), n_iss)
    log(f"Post-plane phase(ISS ahead +)={phase:.2f} deg")

    r1 = vlen(vessel.position(eci))
    r2 = iss.orbit.semi_major_axis
    tau = math.pi * math.sqrt(((r1 + r2) * 0.5) ** 3 / mu)
    ideal_lead = 180.0 - math.degrees(2.0 * math.pi * tau / iss.orbit.period)

    # If ISS is behind ideal_lead (phase < ideal_lead - 1.5 or phase > 160), raise Ap so ISS catches up
    if phase < ideal_lead - 1.5 or phase > 160.0:
        behind_deg = (ideal_lead - phase) if phase < ideal_lead - 1.5 else (360.0 - phase + ideal_lead)
        behind_deg = clamp(behind_deg + 1.5, 1.0, 180.0)
        t_iss = iss.orbit.period
        t_target = t_iss * (1.0 + behind_deg / 360.0)
        a_target = (mu * (t_target / (2.0 * math.pi)) ** 2) ** (1.0 / 3.0)
        r_now = vlen(vessel.position(eci))
        r_ap_new = clamp(2.0 * a_target - r_now, re + 225000.0, re + 750000.0)
        log(f"ISS behind ideal_lead by {behind_deg:.1f} deg -> Raising phasing Ap to {(r_ap_new-re)/1000:.1f} km")
        while vessel.orbit.apoapsis_altitude < r_ap_new - re - 1000.0:
            check_staging()
            point_eci(vessel, sc, eci, vessel.velocity(eci))
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(vessel.velocity(eci))), -1.0, 1.0)))
            vessel.control.throttle = 0.0 if ang > 8.0 else clamp((r_ap_new - re - vessel.orbit.apoapsis_altitude) / 20000.0, 0.08, 1.0)
            time.sleep(0.05)
        vessel.control.throttle = 0.0
        for _ in range(4):
            phase = compute_phase_deg(vessel.position(eci), iss.position(eci), n_iss)
            if ideal_lead - 1.0 <= phase <= ideal_lead + 8.0:
                break
            t_wait = min(vessel.orbit.period, max(120.0, vessel.orbit.time_to_periapsis))
            safe_warp_to(sc, vessel, sc.ut + t_wait - 20.0)
        if vessel.orbit.apoapsis_altitude > 185000.0:
            trim_ap_at_pe(178000.0)
            log(f"Restored parking orbit: Ap={vessel.orbit.apoapsis_altitude/1000:.2f}km Pe={vessel.orbit.periapsis_altitude/1000:.2f}km")

    for orb_i in range(15):
        n_iss = get_orbit_normal(iss, sc.ut, eci)
        phase = compute_phase_deg(vessel.position(eci), iss.position(eci), n_iss)
        r1 = vlen(vessel.position(eci))
        r2 = iss.orbit.semi_major_axis
        tau = math.pi * math.sqrt(((r1 + r2) * 0.5) ** 3 / mu)
        ideal_lead = 180.0 - math.degrees(2.0 * math.pi * tau / iss.orbit.period)
        log(f"Phasing check {orb_i}: phase={phase:.2f} deg, ideal_lead={ideal_lead:.2f} deg")
        if ideal_lead - 2.0 <= phase <= ideal_lead + 5.0:
            break
        if phase < ideal_lead - 2.0:
            break
        w_us = 360.0 / vessel.orbit.period
        w_iss = 360.0 / iss.orbit.period
        rate = max(1e-4, w_us - w_iss)
        dt_est = (phase - ideal_lead) / rate
        step = clamp(dt_est * 0.75, 120.0, vessel.orbit.period * 2.0)
        safe_warp_to(sc, vessel, sc.ut + step)

    period = vessel.orbit.period
    best_tb = sc.ut + 45.0
    best_dist = 1e12
    best_tau = 2650.0
    r2_iss = iss.orbit.semi_major_axis
    for dt in range(45, int(period * 1.05), 10):
        tb = sc.ut + dt
        p_b = vessel.orbit.position_at(tb, eci)
        v_b = orbit_vel_at(vessel.orbit, tb, eci)
        r1 = vlen(p_b)
        tau = math.pi * math.sqrt(((r1 + r2_iss) * 0.5) ** 3 / mu)
        dv_hoh = max(0.0, math.sqrt(mu / r1) * (math.sqrt(2.0 * r2_iss / (r1 + r2_iss)) - 1.0))
        v_after = vadd(v_b, vmul(vnorm(v_b), dv_hoh))
        p_arr, _ = rk4_propagate(p_b, v_after, mu, tau, steps=48)
        p_iss_arr = iss.orbit.position_at(tb + tau, eci)
        miss = vlen(vsub(p_arr, p_iss_arr))
        if miss < best_dist:
            best_dist = miss
            best_tb = tb
            best_tau = tau

    log(f"Hohmann burn UT={best_tb:.1f} (in {best_tb-sc.ut:.0f}s), tau={best_tau:.0f}s, pred_prograde_miss={best_dist/1000:.2f}km")
    if best_tb - sc.ut > 30.0:
        safe_warp_to(sc, vessel, best_tb - 25.0)

    if stage_num == 2:
        log("Staging to Service Module (Poodle) before transfer & docking")
        vessel.control.throttle = 0.0
        time.sleep(0.2)
        vessel.control.activate_next_stage()
        time.sleep(0.6)
        vessel.control.activate_next_stage()
        if e3 is not None and not e3.active:
            e3.active = True
        stage_num = 3

    while sc.ut < best_tb - 2.0:
        point_eci(vessel, sc, eci, vessel.velocity(eci))
        time.sleep(0.05)

    t_arr = best_tb + best_tau
    target_ap_hoh = iss.orbit.apoapsis_altitude
    if vessel.orbit.apoapsis_altitude <= target_ap_hoh - 400.0:
        log(f"Executing prograde Hohmann burn to Ap={target_ap_hoh/1000:.1f}km...")
        burn_started = False
        t_hoh_start = time.time()
        while vessel.orbit.apoapsis_altitude < target_ap_hoh - 400.0 and (not burn_started or time.time() - t_hoh_start < 30.0):
            v_pro = vessel.velocity(eci)
            point_eci(vessel, sc, eci, v_pro)
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(v_pro)), -1.0, 1.0)))
            if ang > 8.0:
                vessel.control.throttle = 0.0
            else:
                if not burn_started:
                    burn_started = True
                    t_hoh_start = time.time()
                rem_ap = target_ap_hoh - vessel.orbit.apoapsis_altitude
                vessel.control.throttle = clamp(rem_ap / 6000.0, 0.08, 1.0)
            time.sleep(0.05)
        vessel.control.throttle = 0.0
    elif vessel.orbit.apoapsis_altitude >= target_ap_hoh + 1000.0:
        log(f"Executing retrograde Hohmann trim to Ap={target_ap_hoh/1000:.1f}km...")
        burn_started = False
        t_hoh_start = time.time()
        while vessel.orbit.apoapsis_altitude > target_ap_hoh + 400.0 and vessel.orbit.periapsis_altitude > 158000.0 and (not burn_started or time.time() - t_hoh_start < 30.0):
            v_retro = vmul(vessel.velocity(eci), -1.0)
            point_eci(vessel, sc, eci, v_retro)
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(v_retro)), -1.0, 1.0)))
            if ang > 8.0:
                vessel.control.throttle = 0.0
            else:
                if not burn_started:
                    burn_started = True
                    t_hoh_start = time.time()
                rem_ap = vessel.orbit.apoapsis_altitude - target_ap_hoh
                vessel.control.throttle = clamp(rem_ap / 6000.0, 0.08, 1.0)
            time.sleep(0.05)
        vessel.control.throttle = 0.0
    log(f"Hohmann burn done: Ap={vessel.orbit.apoapsis_altitude/1000:.2f}km Pe={vessel.orbit.periapsis_altitude/1000:.2f}km")

    # Mid-course corrections at 45% and 80% of transfer
    for frac in (0.45, 0.80):
        t_mcc = sc.ut + (t_arr - sc.ut) * frac
        if t_mcc - sc.ut > 60.0:
            safe_warp_to(sc, vessel, t_mcc - 15.0)
        best_tc = t_arr
        best_m = 1e12
        for off in range(-300, 305, 5):
            tc = t_arr + off
            if tc <= sc.ut + 40.0:
                continue
            m = vlen(vsub(vessel.orbit.position_at(tc, eci), iss.orbit.position_at(tc, eci)))
            if m < best_m:
                best_m = m
                best_tc = tc
        t_arr = best_tc
        log(f"MCC check: closest approach {best_m/1000:.2f}km at dt={t_arr-sc.ut:.0f}s")
        if best_m > 250.0 and t_arr - sc.ut > 90.0:
            p_iss_arr = iss.orbit.position_at(t_arr, eci)
            dv_preview = solve_intercept_dv(vessel.position(eci), vessel.velocity(eci), p_iss_arr, mu, t_arr - sc.ut)
            log(f"MCC preview dv={vlen(dv_preview):.1f} m/s")
            if vlen(dv_preview) < 120.0:
                execute_live_dv_burn(
                    sc, vessel, eci,
                    lambda: solve_intercept_dv(vessel.position(eci), vessel.velocity(eci), iss.orbit.position_at(t_arr, eci), mu, t_arr - sc.ut),
                    stop_tol=0.35, max_time=30.0, min_pe=150000.0
                )

    if t_arr - sc.ut > 90.0:
        safe_warp_to(sc, vessel, t_arr - 75.0)

    # Phase 4: Rendezvous & Relative Velocity Nulling
    sc.target_vessel = iss
    log("Starting rendezvous approach...")
    ap.engage()
    last_rv_log = 0.0
    while True:
        p_rel = vsub(iss.position(eci), vessel.position(eci))
        dist = vlen(p_rel)
        v_rel = vsub(vessel.velocity(eci), iss.velocity(eci))
        if dist < 100.0 and vlen(v_rel) < 0.7:
            vessel.control.throttle = 0.0
            break
        desired_speed = clamp(dist / 35.0, 0.5, 45.0)
        v_des = vmul(vnorm(p_rel), desired_speed)
        dv_vec = vsub(v_des, v_rel)
        dv_mag = vlen(dv_vec)
        if dv_mag > 0.35:
            point_eci(vessel, sc, eci, dv_vec)
            nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
            ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(dv_vec)), -1.0, 1.0)))
            vessel.control.throttle = 0.0 if ang > 12.0 else clamp(dv_mag / 8.0, 0.05, 0.8)
        else:
            vessel.control.throttle = 0.0
        if time.time() - last_rv_log > 3.0:
            last_rv_log = time.time()
            log(f"Rendezvous dist={dist:.1f}m v_rel={vlen(v_rel):.2f}m/s dv={dv_mag:.2f}m/s throt={vessel.control.throttle:.2f}")
        time.sleep(0.1)
    vessel.control.throttle = 0.0
    log(f"Rendezvous complete: dist={vlen(vsub(iss.position(eci), vessel.position(eci))):.1f}m")

    # Find ISS open size-1 dockingPort2
    iss_ports = []
    for _ in range(15):
        try:
            all_dps = iss.parts.docking_ports
            for dp in all_dps:
                log(f"  ISS port found: {dp.part.name} ({dp.part.title}) state={dp.state}")
            iss_ports = [dp for dp in all_dps if dp.part.name == 'dockingPort2' and dp.state == sc.DockingPortState.ready]
            if iss_ports:
                break
        except Exception as exc:
            log(f"  Waiting for ISS parts to load: {exc}")
        time.sleep(0.5)
    if not iss_ports:
        iss_ports = [dp for dp in iss.parts.docking_ports if dp.state == sc.DockingPortState.ready]
    iss_port = iss_ports[0]
    our_port = [dp for dp in vessel.parts.docking_ports if dp.part.name == 'dockingPort2'][0]
    sc.target_docking_port = iss_port
    vessel.parts.controlling = our_port.part
    log(f"Targeting ISS port: {iss_port.part.name} ({iss_port.part.title})")

    vessel.control.rcs = True
    standoff = 20.0
    phase_dock = 'standoff'
    last_dock_log = 0.0
    while True:
        if our_port.state == sc.DockingPortState.docked or any(c.name == 'Valentina Kerman' for c in sc.active_vessel.crew):
            log(f"DOCKED! port_state={our_port.state}, active_crew={[c.name for c in sc.active_vessel.crew]}")
            break

        p_t = iss_port.position(eci)
        d_t = vnorm(iss_port.direction(eci))
        p_o = our_port.position(eci)
        v_rel = vsub(vessel.velocity(eci), iss.velocity(eci))

        point_eci(vessel, sc, eci, vmul(d_t, -1.0))

        rel_vec = vsub(p_o, p_t)
        axial = dot(rel_vec, d_t)
        lat_vec = vsub(rel_vec, vmul(d_t, axial))
        lat_err = vlen(lat_vec)

        if phase_dock == 'standoff':
            if axial < 6.0 and lat_err < 25.0:
                lat_dir = vnorm(lat_vec) if lat_err > 1.0 else vnorm(cross(d_t, (0.0, 1.0, 0.0)))
                target_pt = vadd(p_t, vadd(vmul(lat_dir, 28.0), vmul(d_t, 10.0)))
            else:
                target_pt = vadd(p_t, vmul(d_t, standoff))
                if lat_err < 0.6 and abs(axial - standoff) < 1.5 and vlen(v_rel) < 0.4:
                    phase_dock = 'approach'
                    log("Standoff achieved -> final docking approach")
        else:
            target_axial = max(0.0, axial - 1.5)
            if axial < 2.0:
                target_axial = -0.3
            target_pt = vadd(p_t, vmul(d_t, target_axial))

        err_pos = vsub(target_pt, p_o)
        dist_pt = vlen(err_pos)
        max_spd = 1.2 if phase_dock == 'standoff' else (0.5 if axial > 5.0 else 0.22)
        v_cmd = vmul(vnorm(err_pos), clamp(dist_pt * 0.25, 0.0, max_spd))
        dv_rcs = vsub(v_cmd, v_rel)

        dv_vf = sc.transform_direction(dv_rcs, eci, vessel.reference_frame)
        vessel.control.right = clamp(dv_vf[0] * 1.5, -1.0, 1.0)
        vessel.control.forward = clamp(dv_vf[1] * 1.5, -1.0, 1.0)
        vessel.control.up = clamp(-dv_vf[2] * 1.5, -1.0, 1.0)

        if time.time() - last_dock_log > 3.0:
            last_dock_log = time.time()
            log(f"Docking [{phase_dock}] axial={axial:.2f}m lat={lat_err:.2f}m v_rel={vlen(v_rel):.2f}m/s state={our_port.state}")
        time.sleep(0.05)

    vessel.control.forward = 0.0
    vessel.control.right = 0.0
    vessel.control.up = 0.0
    vessel.control.rcs = False
    ap.disengage()
    time.sleep(2.0)

    # Phase 5: Crew Verification & Transfer
    vessel = sc.active_vessel
    pod_part = [p for p in vessel.parts.all if p.name == 'mk1-3pod'][0]
    target_names = ["Valentina Kerman", "Bill Kerman", "Bob Kerman"]
    log("Pre-transfer crew manifest:")
    for c in vessel.crew:
        log(f"  Crew: {c.name} in part={c.part.name} ({c.part.title})")

    for name in target_names:
        matches = [c for c in vessel.crew if c.name == name]
        if not matches:
            raise RuntimeError(f"Missing crew: {name}")
        c = matches[0]
        if c.part != pod_part:
            log(f"Transferring {name} from {c.part.name} to {pod_part.name}")
            sc.transfer_crew(c, pod_part)
            time.sleep(0.5)

    log("Post-transfer pod crew:")
    for c in pod_part.crew:
        log(f"  In mk1-3pod: {c.name}")

    # Safe Undock
    cand_ports = [dp for dp in vessel.parts.docking_ports if dp.part.name == 'dockingPort2' and dp.state == sc.DockingPortState.docked]
    docked_port = None
    for dp in cand_ports:
        if dp.part.parent and dp.part.parent.name == 'probeStackSmall':
            docked_port = dp
            break
    if docked_port is None and cand_ports:
        docked_port = cand_ports[0]

    log(f"Undocking via {docked_port.part.name} (state={docked_port.state})")
    docked_port.undock()
    time.sleep(2.0)
    vessel = sc.active_vessel
    if any(p.name == 'cupola' for p in vessel.parts.all):
        log("Native undock() did not separate -> checking ModuleDockingNode events_by_id")
        for m in docked_port.part.modules:
            if 'Docking' in m.name:
                ebid = getattr(m, 'events_by_id', {})
                log(f"Module {m.name} events={m.events} events_by_id={ebid}")
                triggered = False
                for key in ('Undock', 'Decouple', 'UndockSameVessel'):
                    if key in ebid:
                        m.trigger_event(ebid[key])
                        triggered = True
                        time.sleep(1.5)
                        break
                if not triggered:
                    for ev in m.events:
                        if '解除' in ev or 'Undock' in ev or 'Decouple' in ev or '分离' in ev:
                            m.trigger_event(ev)
                            time.sleep(1.5)
                            break
        vessel = sc.active_vessel

    vessel.control.rcs = True
    ap = vessel.auto_pilot
    ap.engage()
    vessel.control.forward = -0.6
    time.sleep(7.0)
    vessel.control.forward = 0.0
    vessel.control.rcs = False
    iss = get_iss(sc)
    log(f"Undocked! Separation from ISS = {vlen(vsub(vessel.position(eci), iss.position(eci))):.1f}m, crew={[c.name for c in vessel.crew]}")

    time.sleep(15.0)
    log("Deorbit burn to Pe = 45 km...")
    while vessel.orbit.periapsis_altitude > 45000.0:
        v_retro = vmul(vessel.velocity(eci), -1.0)
        point_eci(vessel, sc, eci, v_retro)
        nose_eci = sc.transform_direction((0, 1, 0), vessel.reference_frame, eci)
        ang = math.degrees(math.acos(clamp(dot(vnorm(nose_eci), vnorm(v_retro)), -1.0, 1.0)))
        vessel.control.throttle = 0.0 if ang > 8.0 else clamp((vessel.orbit.periapsis_altitude - 45000.0) / 30000.0, 0.1, 1.0)
        time.sleep(0.05)
    vessel.control.throttle = 0.0
    log(f"Deorbit complete: Ap={vessel.orbit.apoapsis_altitude/1000:.1f}km Pe={vessel.orbit.periapsis_altitude/1000:.1f}km")

    for d in vessel.parts.decouplers:
        if d.part.name == 'Decoupler.2':
            log("Jettisoning Service Module via Decoupler.2")
            d.decouple()
            break
    time.sleep(1.0)

    vessel = sc.active_vessel
    ap = vessel.auto_pilot
    ap.engage()
    drogues = [p for p in vessel.parts.parachutes if p.part.name == 'radialDrogue']
    mains = [p for p in vessel.parts.parachutes if p.part.name == 'parachuteRadial']

    for dt in range(15, int(vessel.orbit.period), 15):
        r_pred = vlen(vessel.orbit.position_at(sc.ut + dt, eci)) - re
        if r_pred < 155000.0:
            if dt > 30:
                safe_warp_to(sc, vessel, sc.ut + dt - 20.0)
            break

    log("Entering atmosphere, holding retrograde...")
    drogues_deployed = False
    mains_deployed = False
    last_re_log = 0.0

    while True:
        fl = vessel.flight(earth.reference_frame)
        alt = fl.mean_altitude
        surf_alt = fl.surface_altitude
        spd = fl.speed
        if alt > 148000.0:
            sc.rails_warp_factor = 3
        else:
            sc.rails_warp_factor = 0

        v_surf_eci = sc.transform_direction(fl.velocity, earth.reference_frame, eci)
        if vlen(v_surf_eci) > 5.0:
            point_eci(vessel, sc, eci, vmul(v_surf_eci, -1.0))

        if not drogues_deployed and surf_alt < 12000.0 and spd < 450.0:
            log(f"Deploying drogues at surf_alt={surf_alt:.0f}m spd={spd:.1f}m/s")
            for p in drogues:
                p.deploy()
            drogues_deployed = True

        if not mains_deployed and surf_alt < 4500.0 and spd < 240.0:
            log(f"Deploying main chutes at surf_alt={surf_alt:.0f}m spd={spd:.1f}m/s")
            for p in mains:
                p.deploy()
            mains_deployed = True

        if time.time() - last_re_log > 5.0:
            last_re_log = time.time()
            log(f"Reentry alt={alt/1000:.1f}km surf={surf_alt:.0f}m spd={spd:.1f}m/s sit={vessel.situation}")

        if vessel.situation in (sc.VesselSituation.landed, sc.VesselSituation.splashed) and spd < 0.5:
            ap.disengage()
            log(f"TOUCHDOWN! situation={vessel.situation}, lat={fl.latitude:.4f}, lon={fl.longitude:.4f}, crew={[c.name for c in vessel.crew]}")
            break
        time.sleep(0.1)


if __name__ == '__main__':
    main()
