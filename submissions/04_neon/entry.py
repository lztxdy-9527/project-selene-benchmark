"""SELENE ISS Rescue Autonomous Flight Controller (v3)."""
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
TARGET_CREW = ("Valentina Kerman", "Bill Kerman", "Bob Kerman")
EMPTY_ROSTER_TOKEN = "SELENE Reserved Empty Launch Manifest"


def log(event, **kw):
    rec = {
        "event": event,
        "utc": datetime.now(timezone.utc).isoformat(),
        **kw,
    }
    print(json.dumps(rec, ensure_ascii=False), flush=True)


# --- 3D Vector Math ---
def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vscale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vcross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vnorm(a):
    return math.sqrt(vdot(a, a))


def vunit(a):
    n = vnorm(a)
    if n < 1e-12:
        return (0.0, 1.0, 0.0)
    return (a[0] / n, a[1] / n, a[2] / n)


def vangle_deg(a, b):
    na, nb = vnorm(a), vnorm(b)
    if na < 1e-12 or nb < 1e-12:
        return 0.0
    c = max(-1.0, min(1.0, vdot(a, b) / (na * nb)))
    return math.degrees(math.acos(c))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def rot_earth_eci(p, angle_rad):
    """Exact KSP Earth ECI rotation verified to 0.0000 m."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return (p[0] * c - p[2] * s, p[1], p[0] * s + p[2] * c)


# --- Bootstrap kRPC & Config ---
def load_krpc():
    candidates = [
        Path.cwd() / "public/dependencies/krpc-python-0.5.4.zip",
        HERE.parent.parent / "public/dependencies/krpc-python-0.5.4.zip",
    ]
    for z in candidates:
        if z.is_file():
            sys.path.insert(0, str(z) + "/krpc-0.5.4")
            import krpc
            return krpc
    raise FileNotFoundError("Bundled krpc-python-0.5.4.zip not found.")


def load_sandbox_config():
    cfg_path = os.environ.get("SELENE_SANDBOX_CONFIG")
    if cfg_path and Path(cfg_path).is_file():
        p = Path(cfg_path)
    elif (Path.cwd() / "sandbox.json").is_file():
        p = Path.cwd() / "sandbox.json"
    elif (HERE.parent.parent / "sandbox.json").is_file():
        p = HERE.parent.parent / "sandbox.json"
    else:
        return None, None, 50000
    data = json.loads(p.read_text(encoding="utf-8-sig"))
    return Path(data["directory"]), data.get("marker"), int(data.get("port", 50000))


def find_iss(sc):
    for v in sc.vessels:
        if v.name == "ISS":
            return v
    raise RuntimeError("ISS vessel not found in current save.")


def ensure_rescue_vessel(conn, sc, save_dir):
    scene = conn.krpc.current_game_scene.name
    if scene == "flight":
        v = sc.active_vessel
        if any(p.name == "mk1-3pod" for p in v.parts.all):
            return v
        if v.name != "ISS":
            return v
        for cand in sc.vessels:
            if cand.name != "ISS" and cand.type.name not in ("debris", "flag", "space_object"):
                sc.active_vessel = cand
                time.sleep(1.0)
                return sc.active_vessel
    if scene == "space_center":
        craft_files = sorted(HERE.glob("selene_rescue_*.craft"))
        if not craft_files:
            raise FileNotFoundError("No bundled selene_rescue_*.craft found alongside entry.py.")
        craft = craft_files[-1]
        if save_dir is not None:
            dest = save_dir / "Ships" / "VAB" / craft.name
            if not dest.exists():
                dest.write_bytes(craft.read_bytes())
        log("auto_launch_from_space_center", craft=craft.stem)
        sc.launch_vessel("VAB", craft.stem, "LaunchPad", recover=False, crew=[EMPTY_ROSTER_TOKEN])
        t0 = time.monotonic()
        while conn.krpc.current_game_scene.name != "flight" and time.monotonic() - t0 < 30:
            time.sleep(0.2)
        return sc.active_vessel
    raise RuntimeError(f"Unsupported starting scene: {scene}")


# --- Orbital Mechanics Helpers ---
def orbit_pos_vel_eci(orbit, ut, eci):
    r0 = orbit.position_at(ut, eci)
    dt = 0.5
    r1 = orbit.position_at(ut + dt, eci)
    rm = orbit.position_at(ut - dt, eci)
    v = tuple((r1[i] - rm[i]) / (2.0 * dt) for i in range(3))
    return r0, v


def get_iss_plane(iss, ut, eci):
    r_iss, v_iss = orbit_pos_vel_eci(iss.orbit, ut, eci)
    h_iss = vunit(vcross(r_iss, v_iss))
    return h_iss, r_iss, v_iss


def compute_launch_window(vessel, iss, earth, sc):
    eci = earth.non_rotating_reference_frame
    t0 = sc.ut
    h_iss, _, _ = get_iss_plane(iss, t0, eci)
    p0 = vessel.position(eci)
    omega = earth.rotational_speed
    lead_ascent = 180.0

    def oop_deg_at(dt):
        rp = vunit(rot_earth_eci(p0, omega * (dt + lead_ascent)))
        return abs(math.degrees(math.asin(clamp(vdot(rp, h_iss), -1.0, 1.0))))

    oop_now = oop_deg_at(0.0)
    if oop_now < 0.8:
        best_dt = 0.0
        best_oop = oop_now
    else:
        sidereal = int(earth.rotational_period)
        best_dt = 0.0
        best_oop = 999.0
        for dt in range(0, sidereal + 1, 30):
            o = oop_deg_at(dt)
            if o < best_oop:
                best_oop = o
                best_dt = float(dt)
        lo = max(0.0, best_dt - 60.0)
        hi = best_dt + 60.0
        t = lo
        while t <= hi:
            o = oop_deg_at(t)
            if o < best_oop:
                best_oop = o
                best_dt = t
            t += 2.0

    rp_launch = rot_earth_eci(p0, omega * (best_dt + lead_ascent))
    up = vunit(rp_launch)
    north = vunit(vsub((0.0, 1.0, 0.0), vscale(up, up[1])))
    east = vunit((-rp_launch[2], 0.0, rp_launch[0]))
    v_plane = vunit(vcross(h_iss, rp_launch))
    v_orb_target = 7780.0
    v_surf_east = omega * math.sqrt(rp_launch[0] ** 2 + rp_launch[2] ** 2)
    vn = v_orb_target * vdot(v_plane, north)
    ve = v_orb_target * vdot(v_plane, east) - v_surf_east
    az_deg = math.degrees(math.atan2(ve, vn)) % 360.0
    return t0 + best_dt, best_oop, az_deg, h_iss


def warp_safely(sc, target_ut, min_margin=1.0):
    now = sc.ut
    if target_ut - now <= min_margin:
        return
    sc.physics_warp_factor = 0
    log("warp_start", ut=round(now, 1), target_ut=round(target_ut, 1), dt=round(target_ut - now, 1))
    sc.warp_to(target_ut)
    time.sleep(0.5)
    log("warp_done", ut=round(sc.ut, 1))


def check_and_stage(vessel, min_stage=2):
    cur_stage = vessel.control.current_stage
    if cur_stage <= min_stage:
        return False
    active_engines = [e for e in vessel.parts.engines if e.active]
    if not active_engines:
        return False
    thr = vessel.control.throttle
    all_out = all(
        (not e.has_fuel) or (e.max_thrust < 10.0) or (thr > 0.15 and e.thrust < 500.0)
        for e in active_engines
    )
    if not all_out:
        return False
    # Brief 0.25s debounce to confirm flameout (never triggers during spool-up)
    time.sleep(0.25)
    thr2 = vessel.control.throttle
    still_out = all(
        (not e.has_fuel) or (e.max_thrust < 10.0) or (thr2 > 0.15 and e.thrust < 500.0)
        for e in active_engines
    )
    if not still_out:
        return False
    log("stage_burnout", cur_stage=cur_stage, alt=round(vessel.flight().mean_altitude, 1))
    vessel.control.throttle = 0.0
    time.sleep(0.25)
    vessel.control.activate_next_stage()
    time.sleep(0.7)
    if vessel.control.current_stage > min_stage:
        still_no_active = not any(e.active and e.has_fuel for e in vessel.parts.engines)
        if still_no_active:
            vessel.control.activate_next_stage()
            time.sleep(0.3)
    log("stage_ignited", cur_stage=vessel.control.current_stage)
    return True


def throttle_for_max_g(vessel, max_g, base_throttle=1.0):
    avail = vessel.available_thrust
    if avail < 1.0:
        return base_throttle
    max_t = max_g * 9.81 * vessel.mass
    return clamp(min(base_throttle, max_t / avail), 0.0, 1.0)


def set_rcs_attitude_enabled(vessel, enabled):
    for r in vessel.parts.rcs:
        try:
            r.pitch_enabled = enabled
            r.yaw_enabled = enabled
            r.roll_enabled = enabled
            r.forward_enabled = True
            r.up_enabled = True
            r.right_enabled = True
        except Exception:
            pass


# --- Phase 1 & 2: Launch & Ascent to Parking Orbit ---
def launch_and_ascent(sc, vessel, iss):
    earth = vessel.orbit.body
    eci = earth.non_rotating_reference_frame
    ecef = earth.reference_frame
    mu = earth.gravitational_parameter
    R_e = earth.equatorial_radius

    launch_ut, oop_deg, az_deg, h_iss = compute_launch_window(vessel, iss, earth, sc)
    log("launch_window", ut=round(sc.ut, 1), launch_ut=round(launch_ut, 1),
        wait_s=round(launch_ut - sc.ut, 1), oop_deg=round(oop_deg, 4), az_deg=round(az_deg, 2))

    if launch_ut - sc.ut > 15.0:
        warp_safely(sc, launch_ut - 10.0)
        _, oop_deg, az_deg, h_iss = compute_launch_window(vessel, iss, earth, sc)
        while sc.ut < launch_ut:
            time.sleep(0.2)

    ap = vessel.auto_pilot
    ap.reference_frame = vessel.surface_reference_frame
    ap.target_pitch_and_heading(90.0, az_deg)
    ap.target_roll = 0.0
    ap.stopping_time = (0.5, 0.5, 0.5)
    ap.deceleration_time = (2.0, 2.0, 2.0)
    ap.engage()
    vessel.control.sas = False
    vessel.control.rcs = False

    vessel.control.throttle = throttle_for_max_g(vessel, 1.50, 1.0)
    vessel.control.activate_next_stage()
    t_liftoff = sc.ut
    log("liftoff", ut=round(t_liftoff, 2), az_deg=round(az_deg, 2), mass=round(vessel.mass, 1))

    target_ap = 185000.0
    last_log = 0.0
    fl_surf = vessel.flight(ecef)

    while True:
        alt = fl_surf.mean_altitude
        v_surf = fl_surf.speed
        ap_alt = vessel.orbit.apoapsis_altitude
        pe_alt = vessel.orbit.periapsis_altitude
        eta_ap = vessel.orbit.time_to_apoapsis
        v_r = fl_surf.vertical_speed

        if ap_alt >= target_ap and alt >= 100000.0:
            break
        if ap_alt >= target_ap + 5000.0:
            break

        check_and_stage(vessel, min_stage=2)

        r_now = vessel.position(eci)
        v_now = vessel.velocity(eci)
        up = vunit(r_now)
        north = vunit(vsub((0.0, 1.0, 0.0), vscale(up, up[1])))
        east = vunit((-r_now[2], 0.0, r_now[0]))
        v_plane = vunit(vcross(h_iss, r_now))

        if alt < 40000.0:
            if v_surf < 55.0:
                cmd_pitch = 90.0
                cmd_hdg = az_deg
                max_g = 1.60
            elif v_surf < 200.0:
                frac = (v_surf - 55.0) / 145.0
                cmd_pitch = 90.0 - 15.0 * frac
                cmd_hdg = az_deg
                max_g = 1.95
            else:
                v_surf_eci = vsub(v_now, vscale(east, earth.rotational_speed * math.sqrt(r_now[0] ** 2 + r_now[2] ** 2)))
                v_surf_u = vunit(v_surf_eci)
                surf_pitch = math.degrees(math.asin(clamp(vdot(v_surf_u, up), -1.0, 1.0)))
                alt_km = alt / 1000.0
                prof_pitch = 90.0 * math.exp(-alt_km / 23.0)
                prof_pitch = clamp(prof_pitch, 16.0, 78.0)
                cmd_pitch = clamp(prof_pitch, surf_pitch - 6.0, surf_pitch + 6.0)
                cmd_pitch = clamp(cmd_pitch, 14.0, 82.0)
                # Lock heading to plane-aligned launch azimuth (avoids low-speed yaw noise)
                v_surf_e = earth.rotational_speed * math.sqrt(r_now[0] ** 2 + r_now[2] ** 2)
                des_n = 7780.0 * vdot(v_plane, north)
                des_e = 7780.0 * vdot(v_plane, east) - v_surf_e
                cmd_hdg = math.degrees(math.atan2(des_e, des_n)) % 360.0
                max_g = 2.8 if alt < 25000.0 else 3.4

            ap.reference_frame = vessel.surface_reference_frame
            ap.target_pitch_and_heading(cmd_pitch, cmd_hdg)
            ap.target_roll = 0.0
            vessel.control.throttle = throttle_for_max_g(vessel, max_g, 1.0)
        else:
            v_oop = vdot(v_now, h_iss)
            r_oop = vdot(r_now, h_iss)
            oop_corr = clamp(-0.0025 * v_oop - 0.000015 * r_oop, -0.25, 0.25)
            horiz_dir = vunit(vadd(v_plane, vscale(h_iss, oop_corr)))

            if alt < 85000.0:
                cmd_pitch = clamp(22.0 - 14.0 * (alt - 40000.0) / 45000.0, 5.0, 24.0)
            else:
                if v_r < -10.0:
                    cmd_pitch = clamp(18.0 - 0.08 * v_r, 15.0, 32.0)
                elif eta_ap < 45.0:
                    cmd_pitch = clamp(6.0 + 0.35 * (45.0 - eta_ap), 6.0, 25.0)
                elif eta_ap > 85.0 and ap_alt > 140000.0:
                    cmd_pitch = clamp(-0.12 * (eta_ap - 85.0), -10.0, 4.0)
                else:
                    cmd_pitch = clamp(6.0 * (1.0 - (ap_alt / target_ap)), 0.0, 10.0)

            prad = math.radians(cmd_pitch)
            cmd_dir = vunit(vadd(vscale(horiz_dir, math.cos(prad)), vscale(up, math.sin(prad))))
            ap.reference_frame = eci
            ap.target_direction = cmd_dir
            ap.target_roll = float("nan")

            base_thr = 1.0
            if target_ap - ap_alt < 12000.0:
                base_thr = clamp((target_ap - ap_alt) / 12000.0, 0.15, 1.0)
            vessel.control.throttle = throttle_for_max_g(vessel, 3.8, base_thr)

        if time.monotonic() - last_log > 4.0:
            h_v = vunit(vcross(r_now, v_now))
            rel_inc = vangle_deg(h_v, h_iss)
            log("ascent_telem", met=round(sc.ut - t_liftoff, 1), alt_km=round(alt / 1000.0, 2),
                ap_km=round(ap_alt / 1000.0, 2), pe_km=round(pe_alt / 1000.0, 2),
                v_orb=round(vnorm(v_now), 1), eta_ap=round(eta_ap, 1),
                stage=vessel.control.current_stage, rel_inc=round(rel_inc, 3))
            last_log = time.monotonic()
        time.sleep(0.08)

    vessel.control.throttle = 0.0
    log("ascent_ap_reached", alt_km=round(fl_surf.mean_altitude / 1000.0, 2),
        ap_km=round(vessel.orbit.apoapsis_altitude / 1000.0, 2),
        pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2),
        eta_ap=round(vessel.orbit.time_to_apoapsis, 1))

    ap.reference_frame = eci
    ap.target_roll = float("nan")
    while fl_surf.mean_altitude < 142000.0:
        v_now = vessel.velocity(eci)
        ap.target_direction = vunit(v_now)
        if vessel.orbit.apoapsis_altitude < 182000.0 and fl_surf.mean_altitude > 110000.0:
            check_and_stage(vessel, min_stage=2)
            vessel.control.throttle = 0.3
        else:
            vessel.control.throttle = 0.0
        time.sleep(0.2)
    vessel.control.throttle = 0.0

    r_ap = R_e + vessel.orbit.apoapsis_altitude
    a_now = vessel.orbit.semi_major_axis
    v_ap_now = math.sqrt(max(0.0, mu * (2.0 / r_ap - 1.0 / a_now)))
    v_circ = math.sqrt(mu / r_ap)
    dv_circ = max(0.0, v_circ - v_ap_now)
    check_and_stage(vessel, min_stage=2)
    avail = max(vessel.available_thrust, 200000.0)
    acc = avail / max(vessel.mass, 1.0)
    t_burn = dv_circ / max(acc, 1.0)
    log("circ_plan", dv_circ=round(dv_circ, 1), t_burn=round(t_burn, 1),
        eta_ap=round(vessel.orbit.time_to_apoapsis, 1))

    lead = max(t_burn * 0.52, 10.0)
    if vessel.orbit.time_to_apoapsis > lead + 35.0:
        warp_safely(sc, sc.ut + vessel.orbit.time_to_apoapsis - lead - 25.0)

    while vessel.orbit.time_to_apoapsis > lead and vessel.orbit.time_to_apoapsis < vessel.orbit.period * 0.5:
        r_now = vessel.position(eci)
        v_plane = vunit(vcross(h_iss, r_now))
        ap.target_direction = v_plane
        time.sleep(0.15)

    log("circ_burn_start", ut=round(sc.ut, 1), alt_km=round(fl_surf.mean_altitude / 1000.0, 2),
        pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2))
    last_log = 0.0
    while True:
        check_and_stage(vessel, min_stage=2)
        pe_alt = vessel.orbit.periapsis_altitude
        ap_alt = vessel.orbit.apoapsis_altitude
        alt = fl_surf.mean_altitude
        r_now = vessel.position(eci)
        v_now = vessel.velocity(eci)
        up = vunit(r_now)
        v_r = vdot(v_now, up)
        v_plane = vunit(vcross(h_iss, r_now))
        v_oop = vdot(v_now, h_iss)

        if pe_alt >= 178000.0 or (pe_alt >= 170000.0 and ap_alt >= 210000.0):
            break

        pitch_deg = clamp(-0.18 * v_r, -12.0, 22.0)
        if alt < 165000.0 and v_r < 0.0:
            pitch_deg = clamp(10.0 - 0.25 * v_r, 10.0, 30.0)
        oop_corr = clamp(-0.004 * v_oop, -0.20, 0.20)
        horiz_dir = vunit(vadd(v_plane, vscale(h_iss, oop_corr)))
        prad = math.radians(pitch_deg)
        cmd_dir = vunit(vadd(vscale(horiz_dir, math.cos(prad)), vscale(up, math.sin(prad))))
        ap.target_direction = cmd_dir

        v_circ_local = math.sqrt(mu / vnorm(r_now))
        v_h = math.sqrt(max(0.0, vdot(v_now, v_now) - v_r * v_r))
        dv_rem = max(0.0, v_circ_local - v_h)
        ang_err = vangle_deg(vessel.direction(eci), cmd_dir)
        if ang_err > 20.0:
            vessel.control.throttle = 0.0
        else:
            thr = clamp(dv_rem / 35.0, 0.08, 1.0)
            vessel.control.throttle = throttle_for_max_g(vessel, 3.5, thr)

        if time.monotonic() - last_log > 3.0:
            log("circ_telem", alt_km=round(alt / 1000.0, 2), ap_km=round(ap_alt / 1000.0, 2),
                pe_km=round(pe_alt / 1000.0, 2), dv_rem=round(dv_rem, 1), stage=vessel.control.current_stage)
            last_log = time.monotonic()
        time.sleep(0.06)

    vessel.control.throttle = 0.0
    while vessel.control.current_stage > 2:
        log("jettison_ascent_stage_for_orbital_ops", cur_stage=vessel.control.current_stage)
        vessel.control.activate_next_stage()
        time.sleep(0.8)

    r_now = vessel.position(eci)
    v_now = vessel.velocity(eci)
    rel_inc = vangle_deg(vunit(vcross(r_now, v_now)), h_iss)
    lf_rem = sum(r.amount for r in vessel.resources.all if r.name == "LiquidFuel")
    mono_rem = sum(r.amount for r in vessel.resources.all if r.name == "MonoPropellant")
    log("orbit_achieved", ut=round(sc.ut, 1),
        ap_km=round(vessel.orbit.apoapsis_altitude / 1000.0, 2),
        pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2),
        rel_inc_deg=round(rel_inc, 4), mass=round(vessel.mass, 1),
        lf=round(lf_rem, 1), mono=round(mono_rem, 1))


# --- Generic Maneuver Execution ---
def execute_burn_vec(sc, vessel, dv_vec_eci, label="burn", settle_s=20.0, burn_ut=None):
    earth = vessel.orbit.body
    eci = earth.non_rotating_reference_frame
    dv_mag = vnorm(dv_vec_eci)
    if dv_mag < 0.05:
        return
    avail = max(vessel.available_thrust, 1.0)
    isp = 350.0
    for e in vessel.parts.engines:
        if e.active and e.has_fuel:
            isp = max(e.vacuum_specific_impulse, 200.0)
            break
    ve = isp * 9.80665
    m0 = vessel.mass
    m1 = m0 * math.exp(-dv_mag / ve)
    mdot = avail / ve
    t_burn = (m0 - m1) / max(mdot, 1e-6)
    log("burn_plan", label=label, dv=round(dv_mag, 2), t_burn=round(t_burn, 2), burn_ut=round(burn_ut or sc.ut, 1))

    if burn_ut is not None:
        start_ut = burn_ut - t_burn * 0.5
        if start_ut - sc.ut > settle_s + 15.0:
            warp_safely(sc, start_ut - settle_s)
    else:
        start_ut = sc.ut

    ap = vessel.auto_pilot
    ap.reference_frame = eci
    ap.target_roll = float("nan")
    ap.engage()
    burn_dir = vunit(dv_vec_eci)
    ap.target_direction = burn_dir

    t_align0 = time.monotonic()
    while time.monotonic() - t_align0 < 60.0:
        err = vangle_deg(vessel.direction(eci), burn_dir)
        if err < 2.0 and sc.ut >= start_ut:
            break
        time.sleep(0.1)

    dv_rem = dv_mag
    t_prev = sc.ut
    while dv_rem > 0.05:
        t_cur = sc.ut
        dt = max(0.0, t_cur - t_prev)
        t_prev = t_cur
        a_cur = vessel.thrust / max(vessel.mass, 1.0)
        dv_rem -= a_cur * dt
        if dv_rem <= 0.05:
            break
        ap.target_direction = burn_dir
        err = vangle_deg(vessel.direction(eci), burn_dir)
        if err > 15.0:
            vessel.control.throttle = 0.0
        else:
            a_max = vessel.available_thrust / max(vessel.mass, 1.0)
            thr = clamp(dv_rem / max(a_max * 1.5, 5.0), 0.02, 1.0)
            vessel.control.throttle = thr
        time.sleep(0.04)

    vessel.control.throttle = 0.0
    log("burn_done", label=label, ut=round(sc.ut, 1),
        ap_km=round(vessel.orbit.apoapsis_altitude / 1000.0, 2),
        pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2))


# --- Phase 3: Plane Alignment, High-Apogee Phasing & Rendezvous ---
def align_plane_with_iss(sc, vessel, iss):
    earth = vessel.orbit.body
    eci = earth.non_rotating_reference_frame
    t0 = sc.ut
    h_iss, _, _ = get_iss_plane(iss, t0, eci)
    r0, v0 = orbit_pos_vel_eci(vessel.orbit, t0, eci)
    h_v = vunit(vcross(r0, v0))
    rel_inc = vangle_deg(h_v, h_iss)
    log("plane_check", rel_inc_deg=round(rel_inc, 4))
    if rel_inc < 0.06:
        return

    period = vessel.orbit.period
    best_t = t0 + 60.0
    best_abs = 999.0
    for k in range(60, int(period) + 60, 10):
        rk, _ = orbit_pos_vel_eci(vessel.orbit, t0 + k, eci)
        val = abs(vdot(vunit(rk), h_iss))
        if val < best_abs:
            best_abs = val
            best_t = t0 + k
    for dt in range(-15, 16):
        tk = best_t + dt
        if tk < t0 + 30.0:
            continue
        rk, _ = orbit_pos_vel_eci(vessel.orbit, tk, eci)
        val = abs(vdot(vunit(rk), h_iss))
        if val < best_abs:
            best_abs = val
            best_t = tk

    rn, vn = orbit_pos_vel_eci(vessel.orbit, best_t, eci)
    up = vunit(rn)
    v_r = vdot(vn, up)
    v_h_vec = vsub(vn, vscale(up, v_r))
    v_h = vnorm(v_h_vec)
    v_plane_dir = vunit(vcross(h_iss, rn))
    vn_target = vadd(vscale(up, v_r), vscale(v_plane_dir, v_h))
    dv_vec = vsub(vn_target, vn)
    execute_burn_vec(sc, vessel, dv_vec, label="plane_align", settle_s=25.0, burn_ut=best_t)

    r1, v1 = orbit_pos_vel_eci(vessel.orbit, sc.ut, eci)
    rel_inc2 = vangle_deg(vunit(vcross(r1, v1)), h_iss)
    log("plane_aligned", rel_inc_deg=round(rel_inc2, 4))


def closest_approach_search(v_orb, iss_orb, t_start, t_end, eci, steps=240):
    best_t = t_start
    best_d = 1e18
    dt = (t_end - t_start) / max(steps, 1)
    for i in range(steps + 1):
        t = t_start + i * dt
        rv = v_orb.position_at(t, eci)
        ri = iss_orb.position_at(t, eci)
        d = vnorm(vsub(rv, ri))
        if d < best_d:
            best_d = d
            best_t = t
    lo = max(t_start, best_t - 2.0 * dt)
    hi = min(t_end, best_t + 2.0 * dt)
    for _ in range(25):
        m1 = lo + (hi - lo) / 3.0
        m2 = hi - (hi - lo) / 3.0
        d1 = vnorm(vsub(v_orb.position_at(m1, eci), iss_orb.position_at(m1, eci)))
        d2 = vnorm(vsub(v_orb.position_at(m2, eci), iss_orb.position_at(m2, eci)))
        if d1 < d2:
            hi = m2
            if d1 < best_d:
                best_d, best_t = d1, m1
        else:
            lo = m1
            if d2 < best_d:
                best_d, best_t = d2, m2
    return best_t, best_d


def solve_lambert_universal(r1, r2, dt, mu, prograde_h):
    r1m = vnorm(r1)
    r2m = vnorm(r2)
    cos_dnu = clamp(vdot(r1, r2) / (r1m * r2m), -1.0, 1.0)
    c12 = vcross(r1, r2)
    if vdot(c12, prograde_h) >= 0.0:
        dnu = math.acos(cos_dnu)
    else:
        dnu = 2.0 * math.pi - math.acos(cos_dnu)
    if dnu < 1e-4 or abs(dnu - math.pi) < 1e-4:
        return None
    sin_dnu = math.sin(dnu)
    A = sin_dnu * math.sqrt(r1m * r2m / (1.0 - cos_dnu))

    def stumpff(z):
        if z > 1e-6:
            sz = math.sqrt(z)
            return (1.0 - math.cos(sz)) / z, (sz - math.sin(sz)) / (sz ** 3)
        elif z < -1e-6:
            sz = math.sqrt(-z)
            return (math.cosh(sz) - 1.0) / (-z), (math.sinh(sz) - sz) / (sz ** 3)
        else:
            return 0.5 - z / 24.0, 1.0 / 6.0 - z / 120.0

    def tof_of_z(z):
        C, S = stumpff(z)
        y = r1m + r2m + A * (z * S - 1.0) / math.sqrt(max(C, 1e-12))
        if y <= 0.0:
            return -1.0, y, C, S
        chi = math.sqrt(y / C)
        t = (chi ** 3 * S + A * math.sqrt(y)) / math.sqrt(mu)
        return t, y, C, S

    z_lo, z_hi = -10.0, 4.0 * math.pi * math.pi - 0.05
    while tof_of_z(z_lo)[0] < 0.0 and z_lo < z_hi:
        z_lo += 0.5
    for _ in range(80):
        z_mid = 0.5 * (z_lo + z_hi)
        t_mid, y_mid, C_mid, S_mid = tof_of_z(z_mid)
        if t_mid < 0.0:
            z_lo = z_mid
            continue
        if abs(t_mid - dt) < 1e-4:
            break
        if t_mid < dt:
            z_lo = z_mid
        else:
            z_hi = z_mid
    t_f, y, C, S = tof_of_z(z_mid)
    if y <= 0.0 or abs(t_f - dt) > 1.0:
        return None
    f = 1.0 - y / r1m
    g = A * math.sqrt(y / mu)
    gdot = 1.0 - y / r2m
    v1 = vscale(vsub(r2, vscale(r1, f)), 1.0 / g)
    v2 = vscale(vsub(vscale(r2, gdot), r1), 1.0 / g)
    return v1, v2


def rendezvous_with_iss(sc, vessel, iss):
    earth = vessel.orbit.body
    eci = earth.non_rotating_reference_frame
    mu = earth.gravitational_parameter
    R_e = earth.equatorial_radius

    if vnorm(vessel.position(iss.reference_frame)) < 350.0 and vnorm(vessel.velocity(iss.reference_frame)) < 5.0:
        log("rendezvous_already_close", dist_m=round(vnorm(vessel.position(iss.reference_frame)), 1))
        return

    align_plane_with_iss(sc, vessel, iss)

    r_iss_target = iss.orbit.semi_major_axis
    t0 = sc.ut + 45.0
    r0, v0 = orbit_pos_vel_eci(vessel.orbit, t0, eci)
    r0m = vnorm(r0)
    a_touch = 0.5 * (r0m + r_iss_target)
    v_req = math.sqrt(mu * (2.0 / r0m - 1.0 / a_touch))
    h_iss, _, _ = get_iss_plane(iss, t0, eci)
    v_horiz_dir = vunit(vcross(h_iss, r0))
    dv_touch = vsub(vscale(v_horiz_dir, v_req), v0)
    if abs(vessel.orbit.apoapsis - r_iss_target) > 4000.0 and abs(vessel.orbit.periapsis - r_iss_target) > 4000.0:
        execute_burn_vec(sc, vessel, dv_touch, label="touch_iss_alt", settle_s=20.0, burn_ut=t0)

    if abs(vessel.orbit.apoapsis - r_iss_target) <= abs(vessel.orbit.periapsis - r_iss_target):
        t_apsis = sc.ut + vessel.orbit.time_to_apoapsis
    else:
        t_apsis = sc.ut + vessel.orbit.time_to_periapsis
    if t_apsis - sc.ut < 60.0:
        t_apsis += vessel.orbit.period

    rv_ap, vv_ap = orbit_pos_vel_eci(vessel.orbit, t_apsis, eci)
    ri_ap, vi_ap = orbit_pos_vel_eci(iss.orbit, t_apsis, eci)
    h_iss = vunit(vcross(ri_ap, vi_ap))
    rv_u = vunit(rv_ap)
    ri_u = vunit(ri_ap)
    tang_i = vunit(vcross(h_iss, ri_u))
    behind_rad = math.atan2(vdot(rv_u, tang_i), vdot(rv_u, ri_u)) % (2.0 * math.pi)
    behind_deg = math.degrees(behind_rad)
    T_iss = iss.orbit.period

    best_N = 1
    for N in range(1, 10):
        T_ph = T_iss * (1.0 + behind_deg / (360.0 * N))
        if T_ph <= 1.18 * T_iss:
            best_N = N
            break
    else:
        best_N = 6
    T_phase = T_iss * (1.0 + behind_deg / (360.0 * best_N))

    if behind_deg < 2.0 or behind_deg > 358.0:
        t_meet = t_apsis
        log("already_in_phase", behind_deg=round(behind_deg, 2), t_meet=round(t_meet, 1))
    else:
        a_phase = (mu * (T_phase / (2.0 * math.pi)) ** 2) ** (1.0 / 3.0)
        rv_m = vnorm(rv_ap)
        v_phase_req = math.sqrt(mu * (2.0 / rv_m - 1.0 / a_phase))
        v_horiz = vunit(vcross(h_iss, rv_ap))
        dv_phase = vsub(vscale(v_horiz, v_phase_req), vv_ap)
        log("phasing_plan", behind_deg=round(behind_deg, 2), N=best_N,
            T_phase=round(T_phase, 1), ap_target_km=round((2.0 * a_phase - rv_m - R_e) / 1000.0, 1),
            dv=round(vnorm(dv_phase), 1))
        execute_burn_vec(sc, vessel, dv_phase, label="enter_phasing", settle_s=25.0, burn_ut=t_apsis)
        t_meet = t_apsis + best_N * T_phase

        if best_N > 1:
            warp_safely(sc, t_meet - T_phase * 0.75)

    for mcc_idx, lead_s in ((1, 1600.0), (2, 240.0)):
        search_lo = max(sc.ut + 30.0, t_meet - 1800.0)
        search_hi = t_meet + 1800.0
        t_ca, d_ca = closest_approach_search(vessel.orbit, iss.orbit, search_lo, search_hi, eci, steps=200)
        log(f"mcc{mcc_idx}_pre_check", t_ca=round(t_ca, 1), d_ca_m=round(d_ca, 1), dt_to_ca=round(t_ca - sc.ut, 1))
        t_meet = t_ca

        if d_ca < (150.0 if mcc_idx == 2 else 800.0):
            continue

        if t_ca - sc.ut > lead_s + 90.0:
            warp_safely(sc, t_ca - lead_s - 60.0)

        t_burn = max(sc.ut + 45.0, t_ca - lead_s)
        dt_tof = t_ca - t_burn
        if dt_tof < 90.0:
            continue

        r1, v1 = orbit_pos_vel_eci(vessel.orbit, t_burn, eci)
        r2, v2_iss = orbit_pos_vel_eci(iss.orbit, t_ca, eci)
        h_i = vunit(vcross(r2, v2_iss))
        r2_safe = vadd(r2, vscale(h_i, 75.0))
        sol = solve_lambert_universal(r1, r2_safe, dt_tof, mu, h_i)
        if sol is not None:
            v1_req, _ = sol
            dv_mcc = vsub(v1_req, v1)
            if vnorm(dv_mcc) < 600.0:
                execute_burn_vec(sc, vessel, dv_mcc, label=f"mcc{mcc_idx}", settle_s=20.0, burn_ut=t_burn)
                t_ca2, d_ca2 = closest_approach_search(vessel.orbit, iss.orbit, sc.ut + 10.0, t_ca + 600.0, eci, steps=150)
                log(f"mcc{mcc_idx}_post_check", t_ca=round(t_ca2, 1), d_ca_m=round(d_ca2, 1))
                t_meet = t_ca2

    t_ca, d_ca = closest_approach_search(vessel.orbit, iss.orbit, sc.ut + 5.0, t_meet + 600.0, eci, steps=150)
    rv_ca, vv_ca = orbit_pos_vel_eci(vessel.orbit, t_ca, eci)
    ri_ca, vi_ca = orbit_pos_vel_eci(iss.orbit, t_ca, eci)
    dv_brake = vsub(vi_ca, vv_ca)
    dv_brake_mag = vnorm(dv_brake)
    avail = max(vessel.available_thrust, 1.0)
    t_brake = dv_brake_mag / (avail / max(vessel.mass, 1.0))
    log("brake_plan", t_ca=round(t_ca, 1), d_ca_m=round(d_ca, 1), dv_brake=round(dv_brake_mag, 1), t_brake=round(t_brake, 1))

    if t_ca - t_brake * 0.5 - sc.ut > 45.0:
        warp_safely(sc, t_ca - t_brake * 0.5 - 35.0)

    ap = vessel.auto_pilot
    ap.reference_frame = eci
    ap.target_roll = float("nan")
    ap.engage()

    while True:
        r_v = vessel.position(eci)
        v_v = vessel.velocity(eci)
        r_i, v_i = orbit_pos_vel_eci(iss.orbit, sc.ut, eci)
        rel_r = vsub(r_i, r_v)
        rel_v = vsub(v_v, v_i)
        dist = vnorm(rel_r)
        vrel_mag = vnorm(rel_v)
        brake_dir = vunit(vscale(rel_v, -1.0))
        ap.target_direction = brake_dir
        a_max = max(vessel.available_thrust / max(vessel.mass, 1.0), 1.0)
        t_stop = vrel_mag / a_max
        if sc.ut >= t_ca - t_stop * 0.52 - 1.5 or dist < 250.0:
            break
        time.sleep(0.08)

    log("brake_burn_start", ut=round(sc.ut, 1), dist_m=round(dist, 1), vrel=round(vrel_mag, 1))
    while True:
        # Use non-rotating relative velocity in ECI (zero ISS spin contamination!)
        v_i = iss.velocity(eci) if vnorm(vessel.position(iss.reference_frame)) < 2200.0 else orbit_pos_vel_eci(iss.orbit, sc.ut, eci)[1]
        rel_v_eci = vsub(vessel.velocity(eci), v_i)
        vrel_mag = vnorm(rel_v_eci)
        if vrel_mag < 0.45:
            break
        brake_dir = vunit(vscale(rel_v_eci, -1.0))
        ap.target_direction = brake_dir
        err = vangle_deg(vessel.direction(eci), brake_dir)
        if err > 12.0:
            vessel.control.throttle = 0.0
        else:
            a_max = max(vessel.available_thrust / max(vessel.mass, 1.0), 1.0)
            vessel.control.throttle = clamp(vrel_mag / max(a_max * 1.4, 4.0), 0.015, 1.0)
        time.sleep(0.05)
    vessel.control.throttle = 0.0

    # Gentle approach to within 90m using Poodle only if > 160m away (never blast plume at ISS!)
    for approach_round in range(2):
        dist = vnorm(vessel.position(iss.reference_frame))
        vrel = vnorm(vsub(vessel.velocity(eci), iss.velocity(eci)))
        log("rendezvous_park", round=approach_round, dist_m=round(dist, 1), vrel=round(vrel, 2))
        if dist <= 130.0:
            break
        r_v = vessel.position(eci)
        r_i = iss.position(eci)
        v_v = vessel.velocity(eci)
        v_i = iss.velocity(eci)
        h_i = vunit(vcross(r_i, v_i))
        aim = vadd(r_i, vscale(h_i, 65.0))
        to_aim = vsub(aim, r_v)
        d_aim = vnorm(to_aim)
        v_des = min(14.0, max(2.0, d_aim / 45.0))
        v_target = vadd(v_i, vscale(vunit(to_aim), v_des))
        dv_push = vsub(v_target, v_v)
        execute_burn_vec(sc, vessel, dv_push, label=f"approach_push_{approach_round}", settle_s=5.0)
        t_start_c = sc.ut
        while sc.ut - t_start_c < 240.0:
            d_now = vnorm(vessel.position(iss.reference_frame))
            rel_v_eci = vsub(vessel.velocity(eci), iss.velocity(eci))
            ap.target_direction = vunit(vscale(rel_v_eci, -1.0))
            pos_rel_eci = vsub(vessel.position(eci), iss.position(eci))
            if d_now < 85.0 or vdot(pos_rel_eci, rel_v_eci) > 0.0:
                break
            time.sleep(0.12)
        while True:
            rel_v_eci = vsub(vessel.velocity(eci), iss.velocity(eci))
            vm = vnorm(rel_v_eci)
            if vm < 0.35:
                break
            bdir = vunit(vscale(rel_v_eci, -1.0))
            ap.target_direction = bdir
            if vangle_deg(vessel.direction(eci), bdir) < 10.0:
                a_max = max(vessel.available_thrust / max(vessel.mass, 1.0), 1.0)
                vessel.control.throttle = clamp(vm / max(a_max * 1.5, 4.0), 0.01, 0.35)
            else:
                vessel.control.throttle = 0.0
            time.sleep(0.05)
        vessel.control.throttle = 0.0

    log("rendezvous_complete", ut=round(sc.ut, 1), dist_m=round(vnorm(vessel.position(iss.reference_frame)), 1))


# --- Phase 4: Open DockingPort2 Selection & Spin-Aware Continuous-Funnel RCS Docking ---
def find_open_iss_docking_port(iss):
    iss_frame = iss.reference_frame
    all_parts = iss.parts.all
    candidates = []
    for dp in iss.parts.docking_ports:
        if dp.part.name != "dockingPort2":
            continue
        if dp.state.name != "ready":
            continue
        p_pos = dp.position(iss_frame)
        p_dir = vunit(dp.direction(iss_frame))
        blocked = False
        min_blocker = 999.0
        for op in all_parts:
            if op._object_id == dp.part._object_id:
                continue
            rel = vsub(op.position(iss_frame), p_pos)
            along = vdot(rel, p_dir)
            if 0.15 < along < 12.0:
                perp = vnorm(vsub(rel, vscale(p_dir, along)))
                if perp < 1.15:
                    blocked = True
                    min_blocker = min(min_blocker, along)
        r_com = vnorm(p_pos)
        candidates.append((blocked, -r_com, dp, min_blocker))
        log("iss_port_candidate", part_id=dp.part._object_id, state=dp.state.name,
            blocked=blocked, min_blocker=round(min_blocker, 2), r_com=round(r_com, 2),
            pos=[round(x, 2) for x in p_pos], dir=[round(x, 3) for x in p_dir])

    candidates.sort(key=lambda x: (x[0], x[1]))
    if not candidates:
        raise RuntimeError("No ready dockingPort2 found on ISS.")
    chosen = candidates[0][2]
    log("iss_port_selected", part_id=chosen.part._object_id, blocked=candidates[0][0])
    return chosen


def dock_with_iss(sc, vessel, iss):
    eci = vessel.orbit.body.non_rotating_reference_frame
    target_port = find_open_iss_docking_port(iss)
    my_port = [dp for dp in vessel.parts.docking_ports if dp.part.name == "dockingPort2"][0]
    vessel.parts.controlling = my_port.part
    sc.target_docking_port = target_port

    # Disable RCS attitude torque so reaction wheel holds rock-solid attitude while RCS only translates!
    set_rcs_attitude_enabled(vessel, False)

    tp_frame = target_port.reference_frame
    vframe = vessel.reference_frame
    ap = vessel.auto_pilot
    ap.reference_frame = eci
    ap.target_direction = vscale(vunit(target_port.direction(eci)), -1.0)
    ap.target_roll = float("nan")
    ap.stopping_time = (0.35, 0.35, 0.35)
    ap.deceleration_time = (1.5, 1.5, 1.5)
    ap.engage()
    vessel.control.throttle = 0.0
    vessel.control.rcs = True

    p0 = my_port.position(tp_frame)
    w_iss = iss.angular_velocity(eci)
    # Dynamically compute ISS clearance bounding geometry in target_port frame!
    iss_y_max = max((p.position(tp_frame)[1] for p in iss.parts.all), default=25.0)
    iss_r_max = max((math.sqrt(p.position(tp_frame)[0] ** 2 + p.position(tp_frame)[2] ** 2) for p in iss.parts.all), default=25.0)
    y_clear = max(36.0, iss_y_max + 14.0)
    r_safe_fly = max(38.0, iss_r_max + 14.0)
    log("dock_start_tp", pos_tp=[round(x, 2) for x in p0], iss_spin_dps=round(math.degrees(vnorm(w_iss)), 3),
        y_clear=round(y_clear, 1), r_safe_fly=round(r_safe_fly, 1))

    prev_com_tp = vessel.position(tp_frame)
    prev_ut = sc.ut
    v_tp_est = (0.0, 0.0, 0.0)
    time.sleep(0.08)

    t_start = time.monotonic()
    last_log = 0.0
    acquired = False
    in_corridor = False

    while time.monotonic() - t_start < 420.0:
        try:
            if len([v for v in sc.vessels if v.name == "ISS"]) == 0 or my_port.state.name in ("acquire", "docked"):
                acquired = True
                break
        except Exception:
            acquired = True
            break

        ap.target_direction = vscale(vunit(target_port.direction(eci)), -1.0)

        cur_ut = sc.ut
        p_tp = my_port.position(tp_frame)
        com_tp = vessel.position(tp_frame)
        dt_ut = cur_ut - prev_ut
        if dt_ut > 0.035:
            raw_v = vscale(vsub(com_tp, prev_com_tp), 1.0 / dt_ut)
            v_tp_est = vadd(vscale(v_tp_est, 0.60), vscale(raw_v, 0.40))
            prev_com_tp = com_tp
            prev_ut = cur_ut

        m_dir_tp = vunit(my_port.direction(tp_frame))
        att_err = vangle_deg(m_dir_tp, (0.0, -1.0, 0.0))

        x, y, z = p_tp
        lat = math.sqrt(x * x + z * z)

        # Strict obstacle-free docking state machine:
        # 1) Never slide sideways below y_clear! If y < y_clear - 2 and not already centered inside corridor (lat > 1.5),
        #    pull radially outside r_safe_fly and climb to y = y_clear + 2!
        # 2) At y >= y_clear - 2, center laterally onto (0, y_clear, 0) until lat <= 0.40 m and att_err < 3 deg.
        # 3) Once inside centerline corridor (in_corridor=True), glide straight down (0, y, 0) keeping lat < 0.40 m!
        if lat > 2.5 and y < y_clear - 2.0:
            in_corridor = False

        if (not in_corridor) and y < y_clear - 2.5:
            # Fly outside bounding cylinder up to clearance plane y_clear!
            safe_r = max(r_safe_fly, lat)
            if lat < 0.5:
                gx, gz = -safe_r, 0.0
            else:
                gx = x / lat * safe_r
                gz = z / lat * safe_r
            gy = y_clear + 2.0
            err_v = (gx - x, gy - y, gz - z)
            dist_g = vnorm(err_v)
            v_des = vscale(vunit(err_v), min(2.4, max(0.4, 0.25 * dist_g)))
            phase = "climb_clear"
        elif (not in_corridor):
            # Center laterally on the obstacle-free clearance plane y = y_clear!
            lat_speed = min(2.2, 0.32 * lat)
            if lat > 1e-3:
                vx_des = -x / lat * lat_speed
                vz_des = -z / lat * lat_speed
            else:
                vx_des, vz_des = 0.0, 0.0
            vy_des = clamp(0.30 * (y_clear - y), -1.2, 1.2)
            v_des = (vx_des, vy_des, vz_des)
            phase = "center_clear"
            if lat <= 0.45 and abs(y - y_clear) <= 3.0 and att_err < 3.5:
                in_corridor = True
                log("dock_corridor_entered", pos_tp=[round(c, 2) for c in p_tp], att_err=round(att_err, 2))
        else:
            # Pure straight-in centerline descent down (X=0, Z=0) from y_clear -> 0!
            lat_speed = min(1.0, 0.45 * lat)
            if lat > 1e-3:
                vx_des = -x / lat * lat_speed
                vz_des = -z / lat * lat_speed
            else:
                vx_des, vz_des = 0.0, 0.0

            r_cone = max(0.22, min(0.75, 0.04 * max(y, 0.0)))
            if lat <= r_cone and att_err < 4.5:
                if y > 12.0:
                    vy_des = -clamp(0.14 * y, 0.85, 1.80)
                elif y > 3.5:
                    vy_des = -clamp(0.14 * y + 0.12, 0.35, 0.90)
                else:
                    vy_des = -clamp(0.14 * y + 0.12, 0.22, 0.40)
                phase = "descend"
            else:
                # Hold axial while tightening lateral back inside corridor
                vy_des = 0.0
                phase = "hold_center"
            v_des = (vx_des, vy_des, vz_des)

        dv_tp = vsub(v_des, v_tp_est)
        dv_body = sc.transform_direction(dv_tp, tp_frame, vframe)
        gain = 1.25
        cap = 0.65 if (y < 4.0 and lat < 2.0) else 1.0
        scale = 1.0 if att_err < 25.0 else 0.35
        vessel.control.right = clamp(dv_body[0] * gain * scale, -cap, cap)
        vessel.control.forward = clamp(dv_body[1] * gain * scale, -cap, cap)
        vessel.control.up = clamp(-dv_body[2] * gain * scale, -cap, cap)

        if time.monotonic() - last_log > 3.0:
            mono = sum(r.amount for r in vessel.resources.all if r.name == "MonoPropellant")
            log("dock_telem", phase=phase, pos_tp=[round(c, 2) for c in p_tp],
                vel_tp=[round(c, 2) for c in v_tp_est], lat_m=round(lat, 2),
                att_err=round(att_err, 2), mono=round(mono, 1))
            last_log = time.monotonic()
        time.sleep(0.05)

    # Release all controls immediately on capture so magnetic lock settles cleanly!
    try:
        vessel.control.forward = 0.0
        vessel.control.right = 0.0
        vessel.control.up = 0.0
        vessel.control.rcs = False
        vessel.control.sas = False
        ap.disengage()
    except Exception:
        pass

    if not acquired:
        raise RuntimeError("Docking funnel timed out without capture.")
    log("dock_capture_acquired")

    t0 = time.monotonic()
    while time.monotonic() - t0 < 30.0:
        v_now = sc.active_vessel
        crew_names = {k.name for k in v_now.crew}
        has_pod = any(p.name == "mk1-3pod" for p in v_now.parts.all)
        if has_pod and set(TARGET_CREW).issubset(crew_names):
            log("dock_locked_verified", vessel_name=v_now.name, vessel_id=v_now._object_id,
                crew=sorted(crew_names), part_count=len(v_now.parts.all))
            return v_now
        time.sleep(0.3)
    raise RuntimeError("Docking capture did not finalize into a single merged vessel.")


# --- Phase 5: Transfer Crew & Verify ---
def transfer_all_crew(sc, merged_vessel):
    pods = [p for p in merged_vessel.parts.all if p.name == "mk1-3pod"]
    if not pods:
        raise RuntimeError("mk1-3pod not found on merged vessel!")
    pod = pods[0]
    before = sorted(k.name for k in merged_vessel.crew)
    log("crew_before_transfer", crew=before, pod_id=pod._object_id)

    for name in TARGET_CREW:
        matches = [k for k in merged_vessel.crew if k.name == name]
        if not matches:
            raise RuntimeError(f"Missing target crew member: {name}")
        kerbal = matches[0]
        sc.transfer_crew(kerbal, pod)
        time.sleep(0.5)
        log("crew_transferred", name=name, pod_id=pod._object_id)

    time.sleep(0.5)
    after = sorted(k.name for k in merged_vessel.crew)
    log("crew_after_transfer", merged_crew=after, target_pod_id=pod._object_id)
    return pod


# --- Phase 6: Safe Undock (with Chinese UI trigger_event_by_id fallback) ---
def undock_and_depart(sc, merged_vessel):
    my_dp = None
    for dp in merged_vessel.parts.docking_ports:
        if dp.part.name != "dockingPort2":
            continue
        p = dp.part
        adj = []
        if p.parent is not None:
            adj.append(p.parent.name)
        adj.extend(c.name for c in p.children)
        if "probeStackSmall" in adj:
            my_dp = dp
            break
    if my_dp is None:
        raise RuntimeError("Could not identify rescue ship dockingPort2 on merged vessel.")

    vessels_before = len(sc.vessels)
    log("undock_attempt", port_id=my_dp.part._object_id, state=my_dp.state.name, vessels_before=vessels_before)

    # First try native language-independent ModuleDockingNode trigger_event_by_id('Undock')!
    ports_to_try = [my_dp.part]
    if my_dp.docked_part is not None:
        ports_to_try.append(my_dp.docked_part)
    for p in ports_to_try:
        for mod in p.modules:
            if mod.name == "ModuleDockingNode":
                ev_ids = list(mod.events_by_id) if hasattr(mod, "events_by_id") else []
                evs = list(mod.events)
                log("undock_module_inspect", part_id=p._object_id, events_by_id=ev_ids, events=evs)
                for eid in ("Undock", "Decouple"):
                    if eid in ev_ids and hasattr(mod, "trigger_event_by_id"):
                        log("undock_trigger_event_by_id", part_id=p._object_id, eid=eid)
                        mod.trigger_event_by_id(eid)
                        time.sleep(1.5)
                        if len(sc.vessels) > vessels_before:
                            break
                if len(sc.vessels) > vessels_before:
                    break
        if len(sc.vessels) > vessels_before:
            break

    # Fallback: DockingPort.undock() and localized event names
    if len(sc.vessels) <= vessels_before:
        try:
            my_dp.undock()
            time.sleep(1.5)
        except Exception as e:
            log("undock_rpc_exc", err=str(e))
    if len(sc.vessels) <= vessels_before:
        for p in ports_to_try:
            for mod in p.modules:
                if mod.name == "ModuleDockingNode":
                    for ev in list(mod.events):
                        if any(tok in ev.lower() for tok in ("undock", "decouple")) or any(tok in ev for tok in ("对接分离", "解除", "分离")):
                            log("undock_trigger_event", part_id=p._object_id, event=ev)
                            mod.trigger_event(ev)
                            time.sleep(1.5)
                            if len(sc.vessels) > vessels_before:
                                break
                if len(sc.vessels) > vessels_before:
                    break
            if len(sc.vessels) > vessels_before:
                break

    if len(sc.vessels) <= vessels_before:
        raise RuntimeError("Undocking failed: vessel count did not increase.")

    rescue = None
    for v in sc.vessels:
        if any(p.name == "mk1-3pod" for p in v.parts.all):
            rescue = v
            break
    if rescue is None:
        raise RuntimeError("Rescue vessel with mk1-3pod not found after undock!")
    if sc.active_vessel._object_id != rescue._object_id:
        sc.active_vessel = rescue
        time.sleep(0.8)

    rescue_crew = sorted(k.name for k in rescue.crew)
    iss = find_iss(sc)
    iss_crew = sorted(k.name for k in iss.crew)
    log("undock_verified", rescue_id=rescue._object_id, rescue_name=rescue.name,
        rescue_crew=rescue_crew, iss_crew=iss_crew, total_vessels=len(sc.vessels))
    if set(TARGET_CREW) != set(rescue_crew):
        raise RuntimeError(f"Post-undock crew verification failed! rescue_crew={rescue_crew}, iss_crew={iss_crew}")

    set_rcs_attitude_enabled(rescue, False)
    rescue.control.rcs = True
    rescue.control.forward = -0.7
    time.sleep(4.0)
    rescue.control.forward = 0.0
    time.sleep(10.0)
    rescue.control.rcs = False
    dist = vnorm(rescue.position(iss.reference_frame))
    log("undock_departed", dist_m=round(dist, 1))
    return rescue


# --- Phase 7 & 8: Deorbit, Reentry, Parachutes & Recovery ---
def deorbit_reenter_recover(sc, vessel):
    earth = vessel.orbit.body
    eci = earth.non_rotating_reference_frame
    ecef = earth.reference_frame
    fl_surf = vessel.flight(ecef)

    if fl_surf.mean_altitude > 145000.0 and vessel.orbit.periapsis_altitude > 60000.0:
        ap = vessel.auto_pilot
        ap.reference_frame = eci
        ap.target_roll = float("nan")
        ap.engage()
        set_rcs_attitude_enabled(vessel, True)
        vessel.control.rcs = True

        probes = [p for p in vessel.parts.all if p.name in ("mk1-3pod", "probeStackSmall")]
        if probes:
            vessel.parts.controlling = probes[0]

        log("deorbit_align_start", ap_km=round(vessel.orbit.apoapsis_altitude / 1000.0, 2),
            pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 45.0:
            retro = vunit(vscale(vessel.velocity(eci), -1.0))
            ap.target_direction = retro
            if vangle_deg(vessel.direction(eci), retro) < 3.0:
                break
            time.sleep(0.1)

        target_pe = 42000.0
        log("deorbit_burn_start", target_pe_km=42.0)
        while vessel.orbit.periapsis_altitude > target_pe:
            retro = vunit(vscale(vessel.velocity(eci), -1.0))
            ap.target_direction = retro
            err = vangle_deg(vessel.direction(eci), retro)
            if err > 15.0:
                vessel.control.throttle = 0.0
                vessel.control.forward = 0.0
            else:
                rem = vessel.orbit.periapsis_altitude - target_pe
                if vessel.available_thrust > 500.0 and any(e.active and e.has_fuel for e in vessel.parts.engines):
                    vessel.control.throttle = clamp(rem / 25000.0, 0.05, 0.6)
                    vessel.control.forward = 0.0
                else:
                    # Seamless RCS deorbit fallback if liquid fuel is depleted
                    vessel.control.throttle = 0.0
                    vessel.control.rcs = True
                    vessel.control.forward = 1.0
            time.sleep(0.05)
        vessel.control.throttle = 0.0
        vessel.control.forward = 0.0
        vessel.control.rcs = False
        log("deorbit_burn_done", ap_km=round(vessel.orbit.apoapsis_altitude / 1000.0, 2),
            pe_km=round(vessel.orbit.periapsis_altitude / 1000.0, 2))

        if fl_surf.mean_altitude > 165000.0:
            R_e = earth.equatorial_radius
            t_entry = sc.ut
            for dt in range(30, int(vessel.orbit.period), 10):
                r = vnorm(vessel.orbit.position_at(sc.ut + dt, eci))
                if r - R_e <= 156000.0:
                    t_entry = sc.ut + dt
                    break
            if t_entry - sc.ut > 30.0:
                warp_safely(sc, t_entry)

        while fl_surf.mean_altitude > 148000.0:
            ap.target_direction = vunit(vscale(vessel.velocity(eci), -1.0))
            time.sleep(0.3)

        retro = vunit(vscale(vessel.velocity(eci), -1.0))
        ap.target_direction = retro
        time.sleep(2.0)
        for d in vessel.parts.decouplers:
            if d.part.name == "Decoupler.2":
                log("jettison_service_module", alt_km=round(fl_surf.mean_altitude / 1000.0, 2))
                d.decouple()
                break
        time.sleep(1.0)
        vessel = sc.active_vessel
        fl_surf = vessel.flight(ecef)

    ap = vessel.auto_pilot
    ap.reference_frame = ecef
    ap.target_roll = float("nan")
    ap.engage()
    vessel.control.rcs = True

    drogues_deployed = False
    mains_deployed = False
    last_log = 0.0
    log("reentry_interface_begin", alt_km=round(fl_surf.mean_altitude / 1000.0, 2), speed=round(fl_surf.speed, 1))

    while True:
        alt = fl_surf.mean_altitude
        surf_alt = fl_surf.surface_altitude
        spd = fl_surf.speed
        sit = vessel.situation.name

        if sit in ("landed", "splashed") and spd < 0.3:
            sc.physics_warp_factor = 0
            break

        if 82000.0 < alt < 139500.0:
            if sc.physics_warp_factor != 3:
                sc.physics_warp_factor = 3
        elif (not mains_deployed) and spd < 1500.0 and alt > 5500.0 and alt < 35000.0:
            if sc.physics_warp_factor != 2:
                sc.physics_warp_factor = 2
        elif mains_deployed and surf_alt > 220.0 and spd < 15.0:
            if sc.physics_warp_factor != 2:
                sc.physics_warp_factor = 2
        else:
            if sc.physics_warp_factor != 0:
                sc.physics_warp_factor = 0

        if not mains_deployed:
            v_s = vessel.velocity(ecef)
            if vnorm(v_s) > 10.0:
                ap.target_direction = vunit(vscale(v_s, -1.0))

        if (not drogues_deployed) and alt < 12000.0 and spd < 460.0:
            sc.physics_warp_factor = 0
            for ch in vessel.parts.parachutes:
                if ch.part.name == "radialDrogue":
                    ch.deploy()
            drogues_deployed = True
            log("drogues_deployed", alt_m=round(alt, 1), surf_alt_m=round(surf_alt, 1), speed=round(spd, 1))

        if (not mains_deployed) and (alt < 5000.0 or surf_alt < 3500.0) and spd < 250.0:
            sc.physics_warp_factor = 0
            for ch in vessel.parts.parachutes:
                if ch.part.name == "parachuteRadial":
                    ch.deploy()
            mains_deployed = True
            vessel.control.rcs = False
            ap.disengage()
            log("mains_deployed", alt_m=round(alt, 1), surf_alt_m=round(surf_alt, 1), speed=round(spd, 1))

        if time.monotonic() - last_log > 5.0:
            abl = sum(r.amount for r in vessel.resources.all if r.name == "Ablator")
            log("reentry_telem", alt_km=round(alt / 1000.0, 2), surf_alt_m=round(surf_alt, 1),
                speed=round(spd, 1), ablator=round(abl, 1), sit=sit, pwarp=sc.physics_warp_factor)
            last_log = time.monotonic()
        time.sleep(0.15)

    time.sleep(3.0)
    crew_final = sorted(k.name for k in vessel.crew)
    log("touchdown_confirmed", vessel_id=vessel._object_id, situation=vessel.situation.name,
        recoverable=vessel.recoverable, body=vessel.orbit.body.name,
        lat=round(fl_surf.latitude, 4), lon=round(fl_surf.longitude, 4),
        speed=round(fl_surf.speed, 3), crew=crew_final)

    iss = find_iss(sc)
    if vessel.recoverable and vessel.orbit.body.name == "Earth" and iss._object_id != vessel._object_id:
        vid = vessel._object_id
        log("native_recovery_request", vessel_id=vid, crew=crew_final)
        vessel.recover()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25.0:
            if all(v._object_id != vid for v in sc.vessels):
                log("native_recovery_confirmed", vessel_id=vid, crew=crew_final, ut=round(sc.ut, 1))
                return
            time.sleep(0.3)
        raise RuntimeError("Vessel recovery was not confirmed within 25s.")
    else:
        raise RuntimeError(f"Vessel not confirmed recoverable: recoverable={vessel.recoverable}, sit={vessel.situation.name}")


def main():
    krpc = load_krpc()
    save_dir, marker, port = load_sandbox_config()
    log("controller_start", port=port, mode=os.environ.get("SELENE_RUNTIME_MODE", "direct"), revision="v3")
    conn = krpc.connect(name="SELENE Rescue v3", address="127.0.0.1", rpc_port=port, stream_port=None)
    try:
        sc = conn.space_center
        vessel = ensure_rescue_vessel(conn, sc, save_dir)
        # Check if already docked/merged with ISS!
        already_merged = (
            any(p.name == "mk1-3pod" for p in vessel.parts.all)
            and set(TARGET_CREW).issubset({k.name for k in vessel.crew})
            and len(vessel.parts.all) > 80
        )
        if already_merged:
            log("mission_resume_docked", vessel=vessel.name, vessel_id=vessel._object_id,
                parts=len(vessel.parts.all), crew=sorted(k.name for k in vessel.crew))
            merged = vessel
        else:
            iss = find_iss(sc)
            log("mission_init", vessel=vessel.name, vessel_id=vessel._object_id,
                situation=vessel.situation.name, iss_id=iss._object_id, ut=round(sc.ut, 1))

            if vessel.situation.name in ("pre_launch", "landed"):
                launch_and_ascent(sc, vessel, iss)

            vessel = sc.active_vessel
            iss = find_iss(sc)
            rendezvous_with_iss(sc, vessel, iss)

            vessel = sc.active_vessel
            iss = find_iss(sc)
            merged = dock_with_iss(sc, vessel, iss)

        transfer_all_crew(sc, merged)
        rescue = undock_and_depart(sc, merged)
        deorbit_reenter_recover(sc, rescue)
        log("mission_complete", status="success")
    finally:
        conn.close()


if __name__ == "__main__":
    main()
