"""Plan atmospheric-clearance-constrained rendezvous transfers."""
import math

from astro import Orbit, add, cross, dot, lambert, norm, scale, sub, unit


def arrival_state(station, t, offset=1350):
    r, v = station.at(t)
    goal = add(r, add(scale(unit(v), -offset), scale(unit(r), -220)))
    return goal, v


def solution(orbit, station, dt, tof, floor):
    start, velocity = orbit.at(dt)
    goal, target_v = arrival_state(station, dt+tof)
    leave, arrive = lambert(start, goal, tof, orbit.mu, station.normal)
    route = Orbit(start, leave, orbit.mu)
    if route.peri < floor:
        raise ValueError('Transfer periapsis inside clearance floor')
    dv1, dv2 = sub(leave, velocity), sub(target_v, arrive)
    return dv1, dv2


def transfer_plan(orbit, station, floor, max_delay=12000):
    best = None

    def test(delay, tof):
        nonlocal best
        if delay < 68 or tof < 330:
            return
        try:
            dv1, dv2 = solution(orbit, station, delay, tof, floor)
        except (ValueError, ZeroDivisionError, OverflowError):
            return
        cost = norm(dv1)+norm(dv2) + .014*(delay+tof)
        if best is None or cost < best[0]:
            best = (cost, delay, tof, dv1, dv2)

    for delay in range(80, max_delay+1, 240):
        for tof in range(450, 5600, 150):
            test(delay, tof)
    if best is None:
        return None
    for step in (65, 18, 5, 1.5):
        _, delay, tof, _, _ = best
        for i in range(-3, 4):
            for j in range(-3, 4):
                test(delay+step*i, tof+step*j)
    return best


def phasing_plan(orbit, station, floor):
    """Select a safe phase drift orbit returning near the next ISS crossing."""
    delay = 100
    r, v = orbit.at(delay)
    radius = norm(r)
    up = scale(r, 1/radius)
    tangent = unit(cross(station.normal, up))
    # Find the next station crossing of the departure bearing, in its own plane.
    phase_r, _ = station.at(delay)
    theta = math.atan2(dot(cross(unit(phase_r), up), station.normal), dot(unit(phase_r), up)) % (2*math.pi)
    dt = theta/station.mean_motion
    candidates = []
    for loops in range(1, 11):
        for station_loops in (loops-1,loops,loops+1):
            coast = dt+station_loops*station.period-100
            semimajor = (orbit.mu*(coast/(2*math.pi*loops))**2)**(1/3)
            opposite_radius = 2*semimajor-radius
            if not floor <= opposite_radius <= 2.6*radius:
                continue
            speed = math.sqrt(orbit.mu*(2/radius-1/semimajor))
            boost = sub(scale(tangent,speed),v)
            cost = 1.75*norm(boost)+.013*coast
            candidates.append((cost,boost,loops,coast,opposite_radius>=radius))
    if not candidates:
        raise RuntimeError('No atmospheric-clearance-constrained phasing orbit')
    _,boost,loops,coast,periapsis = min(candidates)
    return delay,boost,loops,coast,periapsis
