"""SELENE ISS rescue — fully autonomous mission.

place craft -> launch-window wait -> ascent (3 stages) -> circularize ->
phasing + Hohmann transfer to ISS -> proximity ops -> dock on an open dockingPort2 ->
transfer Valentina/Bill/Bob -> undock -> deorbit -> reentry -> land -> recover.

All control is native kRPC (SpaceCenter service). JSON event log on stdout.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
PUBLIC = WORKSPACE / "public"
sys.path.insert(0, str(PUBLIC / "dependencies" / "krpc-python-0.5.4.zip") + "/krpc-0.5.4")
import krpc  # noqa: E402

PILOT = "Jebediah Kerman"
EMPTY_ROSTER_TOKEN = "SELENE Reserved Empty Launch Manifest"
RESCUEES = ["Valentina Kerman", "Bill Kerman", "Bob Kerman"]
TARGET_ALT_APO = 232000.0        # insertion apoapsis (ISS at ~215km)
SIDEREAL = 86164.098903691
T0 = time.time()


def log(event, **kw):
    rec = {"wall_s": round(time.time() - T0, 1), "event": event}
    rec.update(kw)
    print(json.dumps(rec, ensure_ascii=False, default=str), flush=True)


def load_config():
    p = Path(os.environ["SELENE_SANDBOX_CONFIG"])
    cfg = json.loads(p.read_text(encoding="utf-8-sig"))
    return Path(cfg["directory"]).resolve(), int(cfg.get("port", 50000))


SAVE, PORT = load_config()
conn = krpc.connect(name="selene-entry", address="127.0.0.1", rpc_port=PORT, stream_port=None)
sc = conn.space_center
BODY = sc.bodies["Earth"]
MU = BODY.gravitational_parameter
R_BODY = BODY.equatorial_radius
INERT = BODY.non_rotating_reference_frame
ROT = BODY.reference_frame


# ---------------------------------------------------------------- math
def unit(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return tuple(c / n for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def mul(a, s):
    return tuple(x * s for x in a)


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def wrap_pi(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def wait_for(cond, desc, timeout=60, poll=0.25):
    t_end = time.time() + timeout
    while time.time() < t_end:
        try:
            if cond():
                return True
        except Exception:
            pass
        time.sleep(poll)
    raise TimeoutError(desc)


def find_iss():
    for v in sc.vessels:
        if v.name == "ISS":
            return v
    return None


def pstate(p):
    try:
        return p.state.name.lower()
    except Exception:
        return ""


# ---------------------------------------------------------------- placement
def stage_craft(name):
    text = (HERE / "selenerescue.craft").read_text(encoding="utf-8-sig")
    out = []
    for ln in text.splitlines():
        out.append(("ship = " + name) if ln.startswith("ship =") else ln)
    data = ("\n".join(out) + "\n").encode("utf-8")
    dest = SAVE / "Ships" / "VAB" / (name + ".craft")
    if dest.exists():
        if dest.read_bytes() != data:
            return None
    else:
        dest.write_bytes(data)
    return dest


def place_vessel():
    scene = conn.krpc.current_game_scene.name
    if scene == "flight":
        v = sc.active_vessel
        if v.name.startswith("SELENERESCUE") and v.situation.name == "pre_launch" and v.met == 0:
            log("reuse_placed_vessel", name=v.name, id=v._object_id,
                crew=[k.name for k in v.crew])
            return v
        raise RuntimeError("unexpected flight vessel %s" % v.name)
    if scene != "space_center":
        raise RuntimeError("unexpected scene %s" % scene)
    existing = {v.name for v in sc.vessels}
    k = 1
    while ("SELENERESCUE-R%02d" % k) in existing or             (SAVE / "Ships" / "VAB" / ("SELENERESCUE-R%02d.craft" % k)).exists():
        k += 1
    name = "SELENERESCUE-R%02d" % k
    dest = stage_craft(name)
    if dest is None:
        raise RuntimeError("craft name collision")
    assert name in sc.launchable_vessels("VAB"), "staged craft not launchable"
    log("staged_craft", name=name)
    try:
        sc.launch_vessel("VAB", name, "LaunchPad", recover=False, crew=[PILOT])
    except Exception as e:
        log("crewed_launch_failed", error=str(e)[:200])
        sc.launch_vessel("VAB", name, "LaunchPad", recover=False,
                         crew=[EMPTY_ROSTER_TOKEN])
    wait_for(lambda: conn.krpc.current_game_scene.name == "flight", "flight scene after launch")
    v = sc.active_vessel
    assert v.name == name and v.situation.name == "pre_launch", "placement not confirmed"
    crew = [k.name for k in v.crew]
    if not crew:
        assert v.control.state.name != "none", "no crew and no probe control"
    log("placed", name=v.name, id=v._object_id, crew=crew)
    return v


# ---------------------------------------------------------------- launch window
def launch_window(v, iss):
    t = sc.ut
    r1 = iss.orbit.position_at(t - 300, INERT)
    r2 = iss.orbit.position_at(t + 300, INERT)
    h_iss = unit(cross(r1, r2))
    s = unit(v.position(INERT))
    east = unit((-s[2], 0.0, s[0]))
    h_pad = unit(cross(s, east))
    now_ang = math.degrees(math.acos(max(-1.0, min(1.0, dot(h_pad, h_iss)))))
    psi_pad = math.atan2(h_pad[2], h_pad[0])
    psi_iss = math.atan2(h_iss[2], h_iss[0])
    om = 2 * math.pi / SIDEREAL
    dt = ((psi_iss - psi_pad) % (2 * math.pi)) / om
    log("launch_window", now_misalign_deg=round(now_ang, 3),
        dt_to_align_s=round(dt, 1), align_ut=round(t + dt, 1))
    return dt, now_ang


def try_warp_to(ut_target, max_wall=180.0):
    log("warp_begin", target_ut=round(ut_target, 1))
    try:
        sc.warp_to(ut_target)
    except Exception as e:
        log("warp_error", error=str(e))
        return False
    t0 = time.time()
    while sc.ut < ut_target - 1.0:
        if time.time() - t0 > max_wall:
            log("warp_stall", ut=round(sc.ut, 1))
            try:
                sc.warp_to(sc.ut + 5)
            except Exception:
                pass
            return False
        time.sleep(0.25)
    log("warp_done", ut=round(sc.ut, 1))
    return True


# ---------------------------------------------------------------- ascent
PITCH_TABLE = [
    (0, 90.0), (800, 85.0), (2000, 76.0), (4000, 65.0), (7000, 54.0),
    (10000, 45.0), (14000, 36.0), (18000, 29.0), (24000, 22.0),
    (32000, 16.0), (45000, 11.0), (60000, 8.0), (90000, 6.0), (1e9, 4.5),
]


def pitch_program(h):
    for i in range(len(PITCH_TABLE) - 1):
        h0, p0 = PITCH_TABLE[i]
        h1, p1 = PITCH_TABLE[i + 1]
        if h < h1:
            f = (h - h0) / (h1 - h0)
            return p0 + f * (p1 - p0)
    return PITCH_TABLE[-1][1]


def tanks(v, name):
    return [p for p in v.parts.all if p.name == name]


def tank_frac(parts, prop="Oxidizer"):
    """Fraction of propellant in the given tank parts; unknown -> None."""
    fr = []
    for p in parts:
        try:
            mx = p.resources.max(prop)
            am = p.resources.amount(prop)
            fr.append(am / mx if mx else 0.0)
        except Exception:
            fr.append(None)
    known = [x for x in fr if x is not None]
    return (min(known) if known else None), (max(known) if known else None)


def engine_of(v, name):
    for e in v.parts.engines:
        if e.part.name == name:
            return e
    return None


def decouplers_sorted(v):
    ds = [d for d in v.parts.decouplers if d.part.name == "Decoupler.2"]
    ref = v.reference_frame
    ds.sort(key=lambda d: d.part.position(ref)[1])
    return ds  # [lower(S1 sep), upper(S2 sep)]


def separator_of(v):
    for d in v.parts.decouplers:
        if d.part.name == "Separator.2":
            return d
    return None


def ascend(v):
    ap = v.auto_pilot
    ctl = v.control
    ctl.sas = False
    ctl.rcs = False
    ap.reference_frame = INERT
    try:
        ap.stopping_time = (6.0, 6.0, 6.0)
        ap.deceleration_time = (6.0, 6.0, 6.0)
        ap.overshoot = (0.01, 0.01, 0.01)
        ap.roll_threshold = 30.0
    except Exception as e:
        log('ap_tune_fail', error=str(e))

    def up_east():
        s = unit(v.position(INERT))
        e = unit((-s[2], 0.0, s[0]))
        return s, e

    s0, _ = up_east()
    ap.target_direction = s0      # straight up, unambiguous in the inertial frame
    ap.engage()
    mammoth = engine_of(v, "Size3EngineCluster")
    core = tanks(v, "Size3LargeTank")
    r64 = tanks(v, "Rockomax64.BW")
    # pre-ignition sanity: control available (probe fed by RTGs recharges EC)
    t_guard = time.time()
    while (v.control.state.name == "none" or
           v.resources.amount("ElectricCharge") < 50):
        if time.time() - t_guard > 120:
            raise RuntimeError("no control/EC before ignition")
        time.sleep(2.0)
    log("ignition_ready", control=v.control.state.name,
        ec=round(v.resources.amount("ElectricCharge"), 1))
    mammoth.active = True
    ctl.throttle = 1.0
    t_launch = time.time()
    log("liftoff", ut=round(sc.ut, 1))

    phase = "s1"
    last = time.time()
    off_pad = False
    bias = 0.0
    last_set = 0.0
    s_init, _ = up_east()
    ap_target = [s_init]
    while True:
        time.sleep(0.12)
        f = v.flight(ROT)
        alt = f.mean_altitude
        q = f.dynamic_pressure
        g = f.g_force
        apov = v.orbit.apoapsis_altitude
        if not off_pad and (alt > 60 or f.speed > 40):
            off_pad = True
        if time.time() - last > 10:
            last = time.time()
            lo_c, _ = tank_frac(core)
            om = (0.0, 7.2921159e-5, 0.0)
            vsurf = sub(v.velocity(INERT), cross(om, v.position(INERT)))
            log("ascent", phase=phase, alt=round(alt), v=round(f.speed, 1),
                vs=round(f.vertical_speed, 1), pitch=round(f.pitch, 1),
                q=round(q), g=round(g, 2), apov=round(apov),
                core_frac=(round(lo_c, 4) if lo_c is not None else None))

        cur = engine_of(v, "Size3EngineCluster") if phase == "s1" else \
            engine_of(v, "engineLargeSkipper.v2") if phase == "s2" else \
            engine_of(v, "liquidEngine2-2.v2")
        if cur is not None:
            lim = 1.0
            if q > 28000 and alt < 35000:
                lim = min(lim, max(0.35, 28000.0 / max(q, 1)))
            if g > 4.2:
                lim = min(lim, 0.55)
            if abs(cur.thrust_limit - lim) > 0.03:
                cur.thrust_limit = lim

        if phase == "s1":
            lo, _ = tank_frac(core)
            if lo is not None and off_pad and lo < 0.004:
                ctl.throttle = 0.0
                time.sleep(1.0)
                decouplers_sorted(v)[0].decouple()
                v = sc.active_vessel
                sk = engine_of(v, "engineLargeSkipper.v2")
                sk.thrust_limit = 1.0
                sk.active = True
                ap.engage()
                ctl.throttle = 1.0
                phase = "s2"
                log("staging_s1_done", alt=round(alt), v=round(f.speed, 1))
                continue
        elif phase == "s2":
            lo, _ = tank_frac(r64)
            if lo is not None and off_pad and lo < 0.004:
                ctl.throttle = 0.0
                time.sleep(1.0)
                decs = decouplers_sorted(v)
                decs[-1].decouple()   # highest Decoupler.2 = S2/S3 separation
                v = sc.active_vessel
                pd = engine_of(v, "liquidEngine2-2.v2")
                pd.thrust_limit = 1.0
                pd.active = True
                ap.engage()
                ctl.throttle = 1.0
                phase = "s3"
                log("staging_s2_done", alt=round(alt), v=round(f.speed, 1))
                continue

        # attitude: open-loop AoA-bias gravity turn. The autopilot target is
        # updated SLOWLY (every 6 s, step-limited) so the native controller
        # can converge between updates instead of chasing fast retargeting.
        om = (0.0, 7.2921159e-5, 0.0)
        vsurf = sub(v.velocity(INERT), cross(om, v.position(INERT)))
        if norm(vsurf) > 150 and alt > 800:
            if alt < 10000:
                bias_t = 10.0
            elif alt < 25000:
                bias_t = 9.0
            elif alt < 45000:
                bias_t = 12.0
            else:
                bias_t = 15.0
            pdir = unit(vsurf)
            udir = unit(v.position(INERT))
            radb = math.radians(bias_t)
            desired = unit(sub(mul(pdir, math.cos(radb)),
                               mul(udir, math.sin(radb))))
            if time.time() - last_set > 6.0:
                last_set = time.time()
                cur = ap_target[0]
                d = sub(desired, cur)
                step = min(norm(d), 3.5 * math.pi / 180.0)
                if norm(d) > 1e-9:
                    nxt = unit(add(cur, mul(unit(d), step)))
                else:
                    nxt = cur
                ap_target[0] = nxt
                ap.target_direction = nxt
        else:
            if time.time() - last_set > 6.0:
                last_set = time.time()
                s, e = up_east()
                ap_target[0] = s
                ap.target_direction = s

        pev = v.orbit.periapsis_altitude
        # cutoff when a genuine orbit is achieved (periapsis above the
        # atmosphere), not merely when the apoapsis tag reaches target -
        # on a steep trajectory the apoapsis grows early while the vehicle
        # still lacks orbital energy.
        if (pev > 145000) or (apov >= TARGET_ALT_APO and abs(f.vertical_speed) < 70
                              and alt > 80000):
            ctl.throttle = 0.0
            log("meco", phase=phase, alt=round(alt), v=round(f.speed, 1),
                apov=round(apov), pev=round(pev), ut=round(sc.ut, 1))
            break
        if apov > 700000 and f.vertical_speed > 0:
            # over-lofted arc: coast and let the next stage work near apogee
            ctl.throttle = 0.0
            log("meco_loft", phase=phase, alt=round(alt), v=round(f.speed, 1),
                apov=round(apov), ut=round(sc.ut, 1))
            break
        try:
            gone = v._object_id not in [vv._object_id for vv in sc.vessels]
        except Exception:
            gone = True
        if gone:
            raise RuntimeError("vessel destroyed during ascent")
        if time.time() - t_launch > 40 and (
                v.situation.name == "landed" or
                (alt < 100 and f.speed < 40) or
                (alt < 6000 and f.vertical_speed < -60 and
                 time.time() - t_launch > 150)):
            raise RuntimeError("vehicle back on ground during ascent")
        if time.time() - t_launch > 1100:
            raise RuntimeError("ascent watchdog")
    ap.disengage()
    return v


# ---------------------------------------------------------------- burn helpers
def orient(v, direction_inert, settle=12.0, tol=0.03):
    ap = v.auto_pilot
    ap.reference_frame = INERT
    ap.target_direction = unit(direction_inert)
    ap.engage()
    try:
        wait_for(lambda: norm(cross(unit(v.direction(INERT)),
                                    unit(direction_inert))) < tol,
                 "attitude settle", timeout=settle, poll=0.2)
        return True
    except TimeoutError:
        return False


def accel_est(v):
    total = 0.0
    for e in v.parts.engines:
        if e.part.name == "liquidEngine2-2.v2":
            try:
                total += (e.available_thrust or e.max_vacuum_thrust)
            except Exception:
                total += e.max_vacuum_thrust
    return max(0.05, total / max(v.mass, 1.0))


def burn_delta_v(v, engine, dv, direction_inert, meter=0.25, cap=1.0):
    d = unit(direction_inert)
    a0 = dot(v.velocity(INERT), d)
    engine.thrust_limit = min(engine.thrust_limit if engine.thrust_limit > 0 else 1.0, cap)
    engine.active = True
    v.control.throttle = 1.0
    t_end = time.time() + 600
    while dot(v.velocity(INERT), d) - a0 < dv - meter and time.time() < t_end:
        time.sleep(0.05)
        if not engine.thrust:
            break
    v.control.throttle = 0.0
    got = dot(v.velocity(INERT), d) - a0
    log("burn", dv_target=dv, dv_got=round(got, 2), ut=round(sc.ut, 1))
    return got


def rcs_delta_v(v, dv_vec_inert, timeout=180):
    ctl = v.control
    ctl.rcs = True
    d = unit(dv_vec_inert)
    target = dot(v.velocity(INERT), d) + norm(dv_vec_inert)
    ok = orient(v, d, settle=10)
    if not ok:
        log("rcs_orient_timeout")
    t_end = time.time() + timeout
    while dot(v.velocity(INERT), d) < target - 0.03 and time.time() < t_end:
        ctl.forward = 1.0
        time.sleep(0.08)
    ctl.forward = 0.0
    ctl.rcs = False
    log("rcs_burn", dv=round(norm(dv_vec_inert), 2), got=round(dot(v.velocity(INERT), d) - (target - norm(dv_vec_inert)), 2))


# ---------------------------------------------------------------- orbit ops
def circularize(v):
    orb = v.orbit
    r_apo = orb.apoapsis
    v_apo_now = math.sqrt(MU * (2 / r_apo - 1 / orb.semi_major_axis))
    v_circ = math.sqrt(MU / r_apo)
    dv = v_circ - v_apo_now
    a_est = accel_est(v)
    lead = dv / a_est * 0.5 + 4
    log("circ_wait", dv=round(dv, 1), tta=round(orb.time_to_apoapsis, 1),
        a=round(a_est, 2))
    tta = orb.time_to_apoapsis
    if tta - lead > 240:
        log("circ_coast_warp", tta=round(tta, 1))
        try_warp_to(sc.ut + (tta - lead), max_wall=150)
    while orb.time_to_apoapsis > lead:
        time.sleep(0.5)
    f = v.flight(INERT)
    prog = unit(f.prograde)
    ok = orient(v, prog, settle=20)
    if not ok:
        log("circ_orient_timeout")
    pd = engine_of(v, "liquidEngine2-2.v2")
    if pd is None:
        raise RuntimeError("poodle missing at circularization")
    pd.thrust_limit = min(1.0, max(0.05, dv / 60.0))
    burn_delta_v(v, pd, dv, prog, meter=0.3, cap=pd.thrust_limit)
    log("circ_done", apov=round(v.orbit.apoapsis_altitude),
        pev=round(v.orbit.periapsis_altitude), ecc=round(v.orbit.eccentricity, 4))


def arg_lat(orb):
    return orb.argument_of_periapsis + orb.true_anomaly


def plane_trim(v, iss):
    rel = v.orbit.relative_inclination(iss.orbit)
    if rel < 0.004:
        log("plane_ok", rel_deg=round(math.degrees(rel), 3))
        return
    for attempt in (1, -1):
        try:
            ta_an = v.orbit.true_anomaly_at_an(iss.orbit)
            ut_an = v.orbit.ut_at_true_anomaly(ta_an)
            if ut_an < sc.ut + 15:
                ta_dn = v.orbit.true_anomaly_at_dn(iss.orbit)
                ut_an = v.orbit.ut_at_true_anomaly(ta_dn)
            dv_n = 2 * v.flight(INERT).speed * math.sin(rel / 2) * attempt
            node = v.control.add_node(max(ut_an, sc.ut + 25), normal=dv_n)
            dvec = unit(node.burn_vector(INERT))
            orient(v, dvec, settle=16)
            a_est = accel_est(v)
            while node.time_to > node.remaining_delta_v / a_est * 0.5 + 3:
                time.sleep(0.5)
            pd = engine_of(v, "liquidEngine2-2.v2")
            pd.thrust_limit = min(1.0, max(0.03, node.remaining_delta_v / 40.0))
            v.control.throttle = 1.0
            while node.remaining_delta_v > 0.4:
                time.sleep(0.06)
                v.auto_pilot.target_direction = unit(node.burn_vector(INERT))
            v.control.throttle = 0.0
            v.auto_pilot.disengage()
            node.remove()
            rel2 = v.orbit.relative_inclination(iss.orbit)
            log("plane_trim_burn", attempt=attempt, rel_before=round(math.degrees(rel), 3),
                rel_after=round(math.degrees(rel2), 3))
            if rel2 < rel:
                return
        except Exception as e:
            log("plane_trim_error", attempt=attempt, error=str(e))


def phase_and_transfer(v, iss):
    T_i = iss.orbit.period
    r_iss = iss.orbit.semi_major_axis

    def du():
        return wrap_pi(arg_lat(iss.orbit) - arg_lat(v.orbit))

    a_h = (v.orbit.semi_major_axis + r_iss) / 2
    T_h = 2 * math.pi * math.sqrt(a_h ** 3 / MU)
    du_star = -(T_h / 2 - T_i / 2) * (2 * math.pi / T_i)
    need = wrap_pi(du() - du_star)
    log("phase_start", du=round(du(), 4), du_star=round(du_star, 4), need=round(need, 4))

    LO, HI = R_BODY + 135000, R_BODY + 430000
    plan = None
    k = 1
    while k < 45:
        rate = need / (k * T_i)          # required d(du)/dt
        inv_Tm = 1.0 / T_i + rate / (2 * math.pi)
        if inv_Tm <= 0:
            k += 1
            continue
        T_m = 1.0 / inv_Tm
        a_m = (MU * (T_m / (2 * math.pi)) ** 2) ** (1 / 3.0)
        r_me = v.orbit.semi_major_axis
        if need > 0:      # my angle must lag less... need du decreasing: raise orbit
            r_apo = 2 * a_m - r_me
            if LO <= r_apo <= HI:
                dv = math.sqrt(MU * (2 / r_me - 1 / a_m)) - math.sqrt(MU / r_me)
                plan = ("pro", dv, k, r_apo)
                break
        else:            # catch up: lower orbit
            r_peri = 2 * a_m - r_me
            if LO <= r_peri <= HI:
                dv = math.sqrt(MU / r_me) - math.sqrt(MU * (2 / r_me - 1 / a_m))
                plan = ("retro", dv, k, r_peri)
                break
        k += 1
    if plan is None:
        raise RuntimeError("no feasible phasing orbit")
    log("phase_plan", mode=plan[0], dv=round(plan[1], 2), loops=plan[2],
        opposite_r=round(plan[3] - R_BODY))

    f = v.flight(INERT)
    d = unit(f.prograde if plan[0] == "pro" else f.retrograde)
    orient(v, d, settle=12)
    if plan[1] > 3:
        pd = engine_of(v, "liquidEngine2-2.v2")
        burn_delta_v(v, pd, plan[1], d, meter=0.15,
                     cap=min(1.0, max(0.03, plan[1] / 25.0)))
    else:
        rcs_delta_v(v, mul(d, plan[1]))

    # wait for phase alignment
    while True:
        cur = du()
        rate_now = 2 * math.pi * (1 / v.orbit.period - 1 / T_i)
        err = wrap_pi(cur - du_star)
        if abs(err) < 0.0030:
            break
        eta = abs(err / rate_now) if abs(rate_now) > 1e-9 else 1e9
        if eta > 90:
            try_warp_to(sc.ut + min(eta * 0.7, 3600), max_wall=90)
        else:
            time.sleep(min(max(eta - 0.3, 0.05), 5))
    log("phase_aligned", du=round(du(), 5), ut=round(sc.ut, 1))

    # refined transfer node
    r_me = v.orbit.semi_major_axis
    a_h = (r_me + r_iss) / 2
    down = r_me > r_iss
    if down:
        dv_h = math.sqrt(MU / r_me) - math.sqrt(MU * (2 / r_me - 1 / a_h))
    else:
        dv_h = math.sqrt(MU * (2 / r_me - 1 / a_h)) - math.sqrt(MU / r_me)

    best = None
    for dnorm in (-3.0, -1.5, 0.0, 1.5, 3.0):
        node = None
        try:
            node = v.control.add_node(sc.ut + 40, prograde=(-dv_h if down else dv_h),
                                      normal=dnorm)
            dca = node.orbit.distance_at_closest_approach(iss.orbit)
            if best is None or dca < best[0]:
                best = (dca, dnorm)
        except Exception as e:
            log("node_try_error", error=str(e))
        finally:
            if node is not None:
                node.remove()
    log("node_grid", dca=round(best[0]) if best else None,
        normal=best[1] if best else None)

    node = v.control.add_node(sc.ut + 45, prograde=(-dv_h if down else dv_h),
                              normal=(best[1] if best else 0.0))
    dvec = unit(node.burn_vector(INERT))
    orient(v, dvec, settle=16)
    a_est = accel_est(v)
    while node.time_to > node.remaining_delta_v / a_est * 0.5 + 3:
        time.sleep(0.5)
    pd = engine_of(v, "liquidEngine2-2.v2")
    pd.thrust_limit = min(1.0, max(0.03, node.remaining_delta_v / 40.0))
    v.control.throttle = 1.0
    while node.remaining_delta_v > 0.4:
        time.sleep(0.06)
        v.auto_pilot.target_direction = unit(node.burn_vector(INERT))
    v.control.throttle = 0.0
    v.auto_pilot.disengage()
    node.remove()
    log("transfer_burn_done", ut=round(sc.ut, 1))

    try:
        tca = v.orbit.time_of_closest_approach(iss.orbit)
        dca = v.orbit.distance_at_closest_approach(iss.orbit)
        log("post_transfer", dtca=round(tca - sc.ut, 1), dca=round(dca))
        if tca - sc.ut > 900:
            try_warp_to(tca - 700, max_wall=120)
    except Exception as e:
        log("post_transfer_probe_error", error=str(e))


# ---------------------------------------------------------------- proximity & dock
def rel_nav(v, iss):
    t = sc.ut
    ip = iss.orbit.position_at(t, INERT)
    try:
        iv = iss.velocity(INERT)
    except Exception:
        h = 4.0
        iv = mul(sub(iss.orbit.position_at(t + h, INERT),
                     iss.orbit.position_at(t - h, INERT)), 1.0 / (2 * h))
    mp = v.position(INERT)
    mv = v.velocity(INERT)
    return sub(mp, ip), sub(mv, iv)


def probe_ports(iss, rpos):
    ready = []
    for p in iss.parts.docking_ports:
        if p.part.name == "dockingPort2" and pstate(p) == "ready":
            try:
                o = unit(p.direction(INERT))
                ready.append((dot(o, unit(rpos)), p, o))
            except Exception:
                continue
    ready.sort(key=lambda x: -x[0])
    return (ready[0][1], ready[0][2]) if ready else (None, None)


def calibrate_rcs(v):
    ctl = v.control
    ctl.rcs = True
    mapping = {}
    for ch in ("forward", "right", "up"):
        v0 = v.velocity(INERT)
        setattr(ctl, ch, 1.0)
        time.sleep(1.0)
        setattr(ctl, ch, 0.0)
        dv = sub(v.velocity(INERT), v0)
        mapping[ch] = unit(dv) if norm(dv) > 0.015 else None
        log("rcs_calib", ch=ch, dv=[round(x, 3) for x in dv])
    ctl.rcs = False
    return mapping


def approach_and_dock(v, iss):
    log("proximity_start")
    ctl = v.control
    ap = v.auto_pilot
    ap.reference_frame = INERT
    rpos, rvel = rel_nav(v, iss)
    log("rel_state", dist=round(norm(rpos)), relv=round(norm(rvel), 2))
    if norm(rvel) > 1.0:
        d = mul(unit(rvel), -1.0)
        orient(v, d, settle=10)
        if norm(rvel) > 3:
            burn_delta_v(v, engine_of(v, "liquidEngine2-2.v2"), min(norm(rvel) - 0.5, 15),
                         d, meter=0.2, cap=min(1.0, max(0.02, norm(rvel) / 40)))
        else:
            rcs_delta_v(v, mul(d, norm(rvel)))

    port = None
    outward = None
    mapping = None
    standoff = max(200.0, min(900.0, norm(rpos) * 0.5))
    last = time.time()
    t_probe = 0.0
    while True:
        time.sleep(0.15)
        rpos, rvel = rel_nav(v, iss)
        dist = norm(rpos)

        if port is None and time.time() - t_probe > 5:
            t_probe = time.time()
            try:
                port, outward = probe_ports(iss, rpos)
                if port is not None:
                    log("port_selected", standoff=round(standoff))
            except Exception as e:
                log("port_probe_fail", error=str(e))

        # attitude: fixed approach axis once port known
        if port is not None:
            ap.target_direction = mul(outward, -1.0)
            ap.engage()
        else:
            ap.target_direction = unit(rpos)
            ap.engage()

        aim = add(port.position(INERT) if port is not None
                  else iss.orbit.position_at(sc.ut, INERT),
                  mul(outward, standoff) if port is not None else mul(unit(rpos), 100.0))
        mypos = v.position(INERT)
        to_aim = sub(aim, mypos)
        d_aim = norm(to_aim)

        if port is None or dist > 160:
            # far phase: engine micro-burns toward the aim point
            want = min(6.0, 0.5 + d_aim * 0.01)
            vdes = mul(unit(to_aim), want) if d_aim > 3 else (0.0, 0.0, 0.0)
            verr = sub(vdes, rvel)
            if norm(verr) > 0.25 and norm(rvel) < 12:
                nose = unit(v.direction(INERT))
                comp = dot(verr, nose)
                if comp > 0.08:
                    pd = engine_of(v, "liquidEngine2-2.v2")
                    if pd is not None:
                        burn_delta_v(v, pd, min(comp, 4.0), nose, meter=0.12,
                                     cap=min(0.12, max(0.015, comp / 60)))
        else:
            # near phase: calibrated RCS P-control, fixed attitude
            if mapping is None:
                orient(v, mul(outward, -1.0), settle=14)
                mapping = calibrate_rcs(v)
            ctl.rcs = True
            want = min(0.9 if dist > 40 else 0.45, 0.12 + d_aim * 0.012)
            vdes = mul(unit(to_aim), want) if d_aim > 0.6 else (0.0, 0.0, 0.0)
            verr = sub(vdes, rvel)
            for ch, vec in mapping.items():
                if vec is None:
                    continue
                setattr(ctl, ch, max(-1.0, min(1.0, 3.0 * dot(verr, vec))))
            ctl.rcs = False

        # shrink standoff once we hold the current standoff point
        if port is not None and standoff > 3.5 and d_aim < max(12.0, standoff * 0.2):
            standoff = max(3.5, standoff * 0.45)
            log("standoff_shrink", standoff=round(standoff, 1), dist=round(dist))

        if time.time() - last > 20:
            last = time.time()
            log("approach", dist=round(dist), d_aim=round(d_aim),
                standoff=round(standoff), relv=round(norm(rvel), 2))

        myports = [p for p in v.parts.docking_ports if p.part.name == "dockingPort2"]
        if any(pstate(p) == "docked" for p in myports):
            log("docked_confirm", ut=round(sc.ut, 1), dist=round(dist))
            break
        if dist < 2.5 and norm(rvel) < 1.5 and port is not None:
            log("contact_zone", dist=round(dist), relv=round(norm(rvel), 2))
            time.sleep(1.0)

    for ch in ("forward", "right", "up"):
        setattr(ctl, ch, 0.0)
    ctl.rcs = False
    ap.disengage()
    return port


# ---------------------------------------------------------------- crew ops
def my_parts_vessel():
    for vv in sc.vessels:
        try:
            for p in vv.parts.all:
                if p.name == "mk1-3pod":
                    return vv
        except Exception:
            continue
    return None


def free_seat(part):
    return part.crew_capacity - len(part.crew)


def crew_transfer(merged):
    pod = next(p for p in merged.parts.all if p.name == "mk1-3pod")
    cabin = next((p for p in merged.parts.all if p.name == "landerCabinSmall"), None)
    seats = [("Valentina Kerman", pod), ("Bill Kerman", pod)]
    if cabin is not None and free_seat(cabin) > 0:
        seats.append(("Bob Kerman", cabin))
    else:
        seats.append(("Bob Kerman", pod))
    for name, part in seats:
        if free_seat(part) <= 0:
            raise RuntimeError("no free seat in %s for %s" % (part.title, name))
        k = sc.get_kerbal(name)
        if k is None:
            raise RuntimeError("kerbal %s not found" % name)
        sc.transfer_crew(k, part)
        wait_for(lambda: any(x.name == name for x in part.crew),
                 "transfer %s" % name, timeout=120, poll=0.5)
        log("crew_transferred", who=name, part=part.title,
            part_crew=[x.name for x in part.crew])
    for name in RESCUEES:
        try:
            k = sc.get_kerbal(name)
            log("crew_check", who=name, on=getattr(k.on_vessel, "name", None))
        except Exception as e:
            log("crew_check_error", who=name, error=str(e))


def undock_mine(merged):
    pod = next(p for p in merged.parts.all if p.name == "mk1-3pod")
    mine = []
    for p in merged.parts.docking_ports:
        if pstate(p) != "docked":
            continue
        try:
            if norm(sub(p.part.position(merged.reference_frame),
                        pod.position(merged.reference_frame))) < 25:
                mine.append(p)
        except Exception:
            continue
    if not mine:
        raise RuntimeError("my docked port not found")
    port = mine[0]
    try:
        port.undock()
    except Exception as e:
        log("undock_rpc_fail", error=str(e))
        mod = next(m for m in port.part.modules if m.name == "ModuleDockingNode")
        for act in ("Undock", "Decouple"):
            try:
                mod.set_action(act, True)
                log("undock_action_used", action=act)
                break
            except Exception as e2:
                log("undock_action_fail", action=act, error=str(e2))
    # identify my vessel by its Mk1-3 pod
    mine_v = None
    t_end = time.time() + 45
    while time.time() < t_end and mine_v is None:
        for vv in sc.vessels:
            try:
                names = [k.name for k in vv.crew]
                if any(p.name == "mk1-3pod" for p in vv.parts.all) and \
                        (set(RESCUEES) & set(names) or not names):
                    mine_v = vv
                    break
            except Exception:
                continue
        time.sleep(0.5)
    if mine_v is None:
        raise RuntimeError("my separated vessel not found")
    time.sleep(2)
    crew = [k.name for k in mine_v.crew]
    log("undocked", vessel=mine_v.name, id=mine_v._object_id, crew=crew,
        sit=mine_v.situation.name)
    assert set(RESCUEES) <= set(crew), "rescuees not aboard after undock"
    return mine_v


# ---------------------------------------------------------------- deorbit & entry
def deorbit_and_entry(v):
    r_now = norm(v.position(INERT))
    r_target_peri = R_BODY + 38000
    a_t = (r_now + r_target_peri) / 2
    v_now = v.flight(INERT).speed
    v_after = math.sqrt(max(1e6, MU * (2 / r_now - 1 / a_t)))
    dv = max(10.0, min(v_now - v_after, 250.0))
    log("deorbit_plan", dv=round(dv, 1))
    f = v.flight(INERT)
    retro = unit(f.retrograde)
    orient(v, retro, settle=12)
    pd = engine_of(v, "liquidEngine2-2.v2")
    have_pd = pd is not None and tank_frac(tanks(v, "Rockomax32.BW"))[0] > 0.005
    if have_pd:
        pd.thrust_limit = min(1.0, max(0.05, dv / 50.0))
        burn_delta_v(v, pd, dv, retro, meter=0.4, cap=pd.thrust_limit)
    else:
        rcs_delta_v(v, mul(retro, min(dv, 70.0)), timeout=500)
    wait_for(lambda: v.orbit.periapsis_altitude < 80000, "periapsis dropped", timeout=90)

    try:
        for p in v.parts.parachutes:
            p.deploy_altitude = 3200.0 if p.part.name == "radialDrogue" else 1300.0
            p.arm()
        log("chutes_prearmed")
    except Exception as e:
        log("chute_prearm_fail", error=str(e))
    sep = separator_of(v)
    if sep is not None:
        time.sleep(1.0)
        sep.decouple()
        time.sleep(2.0)
        v = sc.active_vessel
    log("capsule_free", mass=round(v.mass, 1), sit=v.situation.name,
        crew=[k.name for k in v.crew])

    ap = v.auto_pilot
    ap.reference_frame = INERT
    f = v.flight(INERT)
    ap.target_direction = unit(f.retrograde)
    ap.engage()
    v.control.rcs = True
    armed = False
    t_entry = time.time()
    while True:
        time.sleep(0.4)
        f = v.flight(ROT)
        alt = f.mean_altitude
        q = f.dynamic_pressure
        speed = f.speed
        if q > 7000 and time.time() - t_entry > 30:
            ap.disengage()
            v.control.sas = True
            log("aero_stable", alt=round(alt), q=round(q))
        if not armed and alt < 58000 and speed < 1700:
            for p in v.parts.parachutes:
                try:
                    p.deploy_altitude = 3200.0 if p.part.name == "radialDrogue" else 1300.0
                    p.arm()
                except Exception as e:
                    log("chute_arm_fail", error=str(e))
            armed = True
            log("chutes_armed", alt=round(alt), speed=round(speed))
        if armed and int(time.time() - t_entry) % 12 == 0:
            log("entry", alt=round(alt), speed=round(speed), g=round(f.g_force, 1))
        if v.situation.name in ("splashed", "landed") and speed < 0.8:
            break
        if time.time() - t_entry > 3000:
            raise RuntimeError("entry timeout")
    for ch in ("forward", "right", "up"):
        setattr(v.control, ch, 0.0)
    v.control.rcs = False
    log("landed", sit=v.situation.name, lat=round(f.latitude, 4),
        lon=round(f.longitude, 4), speed=round(f.speed, 2),
        crew=[k.name for k in v.crew])
    return v


def find_capsule_with_rescuees():
    for vv in sc.vessels:
        if not vv.name.startswith("SELENERESCUE"):
            continue
        try:
            crew = [k.name for k in vv.crew]
        except Exception:
            continue
        if any(r in crew for r in RESCUEES):
            return vv
    return None


def main():
    log("mission_begin", ut=round(sc.ut, 1), scene=conn.krpc.current_game_scene.name)
    scene = conn.krpc.current_game_scene.name
    if scene == "flight":
        cap = find_capsule_with_rescuees()
        if cap is not None and cap.situation.name in ("orbiting", "sub_orbital",
                                                      "escaping"):
            log("resume_deorbit", vessel=cap.name, crew=[k.name for k in cap.crew])
            if cap._object_id != sc.active_vessel._object_id:
                sc.active_vessel = cap
                time.sleep(2.0)
            cap = deorbit_and_entry(cap)
            wait_for(lambda: cap.recoverable, "recoverable", timeout=180)
            log("recoverable", sit=cap.situation.name)
            cap.recover()
            wait_for(lambda: all(vv._object_id != cap._object_id for vv in sc.vessels),
                     "recovered", timeout=90)
            log("native_recovered", crew=RESCUEES)
            log("mission_complete_resumed", wall_s=round(time.time() - T0, 1))
            return
    v = place_vessel()
    iss = find_iss()
    assert iss is not None, "ISS not found"

    dt, mis = launch_window(v, iss)
    if mis < 0.4:
        log("window_now")
    elif dt > 30:
        reached = try_warp_to(sc.ut + max(dt - 250.0, 60.0), max_wall=170)
        if not reached:
            log("warp_gaveup_launch_now", misalign=round(mis, 2))
    time.sleep(2.0)

    v = sc.active_vessel
    v = ascend(v)
    log("post_ascent", apov=round(v.orbit.apoapsis_altitude),
        pev=round(v.orbit.periapsis_altitude))

    circularize(v)
    plane_trim(v, iss)
    phase_and_transfer(v, iss)
    approach_and_dock(v, iss)

    merged = my_parts_vessel()
    log("merged_vessel", name=merged.name, crew=[k.name for k in merged.crew])
    crew_transfer(merged)
    newv = undock_mine(merged)

    newv = deorbit_and_entry(newv)
    wait_for(lambda: newv.recoverable, "recoverable", timeout=180)
    log("recoverable", sit=newv.situation.name)
    newv.recover()
    wait_for(lambda: all(vv._object_id != newv._object_id for vv in sc.vessels),
             "recovered", timeout=90)
    log("native_recovered", crew=RESCUEES + [PILOT])
    log("mission_complete", wall_s=round(time.time() - T0, 1))


if __name__ == "__main__":
    main()
