"""Autonomous SELENE rescue guidance, using only native kRPC controls."""
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import runpy
import socket
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from astro import Orbit, add, angle, clip, cross, dot, hermite_table, norm, reject, scale, sub, unit, wrap
from transfer import arrival_state, phasing_plan, solution, transfer_plan
from proximity import Proximity, native_docked, zero_translation

POD = 'mk1-3pod'
CREW = {'Valentina Kerman', 'Bill Kerman', 'Bob Kerman'}
BOOSTER = 'Size3EngineCluster'
SECOND = 'Size3AdvancedEngine'
SERVICE = 'liquidEngine2-2.v2'
ZERO = (0., 0., 0.)


def log(event, **values):
    print(json.dumps({'event': event, 'utc': datetime.now(timezone.utc).isoformat(), **values},
                     ensure_ascii=False, allow_nan=False), flush=True)


class Guidance:
    def __init__(self, conn, sc):
        self.conn = conn
        self.sc = sc
        self.bind(sc.active_vessel)
        if not any(p.name == POD for p in self.ship.parts.all):
            raise RuntimeError('Rescue pod missing')
        self.iss = next((v for v in sc.vessels if v.name == 'ISS' and v._object_id != self.ship._object_id),None)
        self.docked_pair = None
        if self.iss is None:
            self.docked_pair = self.find_docked_pair()
            self.iss = self.ship
        if not self.ship.name.startswith('SELENE-Rescue-') and self.docked_pair is None:
            raise RuntimeError(f'Expected our own active rescue ship, found {self.ship.name}')
        self.earth = self.ship.orbit.body
        if self.earth.name != 'Earth':
            raise RuntimeError('Unexpected central body')
        self.radius = self.earth.equatorial_radius
        self.mu = self.earth.gravitational_parameter
        self.atmosphere = self.earth.atmosphere_depth
        self.frame = self.earth.non_rotating_reference_frame
        self.omega = self.earth.angular_velocity(self.frame)
        self.flight = self.ship.flight(self.earth.reference_frame)
        ut = sc.ut
        _, iss = self.target_state(ut)
        self.normal = iss.normal
        self.parking = clip(self.iss.orbit.periapsis_altitude - 17_000,
                            self.atmosphere + 42_000, self.atmosphere + 170_000)

    def bind(self, ship):
        self.ship = ship
        self.control = ship.control
        self.ap = ship.auto_pilot
        self.orbit = ship.orbit

    def find_docked_pair(self):
        for port in self.ship.parts.docking_ports:
            if port.part.name != 'dockingPort2' or not native_docked(port):
                continue
            neighbor = [port.part.parent,*port.part.children]
            if any(p is not None and p.name=='HECS2.ProbeCore' for p in neighbor):
                partner = port.docked_part
                if partner is not None and partner.name == 'dockingPort2':
                    return port,partner.docking_port
        raise RuntimeError('No separate ISS or confirmed rescue-to-ISS docking pair')

    def target_state(self, ut):
        orbit = self.iss.orbit
        pos = orbit.position_at(ut, self.frame)
        vel = scale(sub(orbit.position_at(ut+.5, self.frame), orbit.position_at(ut-.5, self.frame)), 1.)
        return pos, Orbit(pos, vel, self.mu)

    def attitude(self, direction):
        self.ap.target_direction = unit(direction)

    def engage(self, direction):
        self.control.sas = False
        self.ap.reference_frame = self.frame
        self.attitude(direction)
        self.ap.engage()

    def coast(self, until, margin=0):
        target = until-margin
        self.control.throttle = 0
        self.control.rcs = False
        before = self.sc.ut
        if target-before > 28:
            cap = 3000. if target-before > 25_000 else 450.
            log('native_warp_request', ut=before, target_ut=target, max_rate=cap)
            self.sc.warp_to(target, cap, 1.)
            if self.sc.warp_factor:
                self.sc.rails_warp_factor = 0
            log('native_warp_arrival',ut=self.sc.ut,target_ut=target,warp_rate=self.sc.warp_rate)
        while self.sc.ut < target:
            time.sleep(.10)

    def launch_window(self):
        for attempt in range(3):
            planned = self.find_launch_window()
            self.coast(planned)
            observed = self.sc.ut
            site = self.ship.position(self.frame)
            _, station = self.target_state(observed)
            cross_track = dot(site,station.normal)
            if abs(observed-planned) < 12 and abs(cross_track) < 145_000:
                self.normal = station.normal
                log('launch_window_confirmed',ut=observed,cross_track_m=cross_track,warp_rate=self.sc.warp_rate)
                return
            log('launch_window_missed',attempt=attempt+1,ut=observed,planned_ut=planned,
                cross_track_m=cross_track)
        raise RuntimeError('Native warp did not preserve a verified launch opportunity')

    def find_launch_window(self):
        now = self.sc.ut
        r = self.ship.position(self.frame)
        _, station = self.target_state(now)
        pole = unit(self.omega)
        fixed = scale(pole, dot(pole, r))
        rotating = sub(r, fixed)
        quadrature = cross(pole, rotating)
        rate = norm(self.omega)
        earliest = None
        for delay in range(18, 86_200, 24):
            theta = rate*delay
            site = add(fixed, add(scale(rotating, math.cos(theta)), scale(quadrature, math.sin(theta))))
            z = dot(site, station.normal)
            if abs(z) > 145_000:
                continue
            rr, _ = station.at(delay)
            projected = unit(reject(site, station.normal))
            phase = math.atan2(dot(cross(projected, unit(rr)), station.normal), dot(projected, unit(rr)))
            score = abs(wrap(phase+.307))*105 + abs(z)/1550 + delay*.00008
            candidate = score, delay, z, math.degrees(phase)
            if earliest is None or candidate < earliest:
                earliest = candidate
        if earliest is None:
            raise RuntimeError('No permissible launch window')
        _, delay, distance, phase = earliest
        log('launch_window', ut=now, launch_ut=now+delay, cross_track_m=distance, target_phase_deg=phase,
            parking_altitude_m=self.parking)
        return now+delay

    def separations(self):
        return {d.part.stage: d for d in self.ship.parts.decouplers
                if d.part.name.startswith('Decoupler') and not d.decoupled}

    def ascent(self):
        self.launch_window()
        ship, control = self.ship, self.control
        engines = {e.part.name: e for e in ship.parts.engines}
        if set(engines) != {BOOSTER, SECOND, SERVICE} or ship.crew_count:
            raise RuntimeError('Unexpected pad vehicle inventory')
        decs = self.separations()
        if not {1, 2, 3} <= decs.keys():
            raise RuntimeError(f'Unexpected staging positions {list(decs)}')
        # The native project interstage stack remains intact until each confirmed burnout.
        active = engines[BOOSTER]
        up = unit(ship.position(self.frame))
        raw_tangent = unit(cross(self.normal, up))
        self.engage(add(up, scale(raw_tangent, .037)))
        control.rcs = False
        # Let the attitude loop establish its turn before the first airspeed sample.
        time.sleep(.85)
        control.throttle = 1
        active.active = True
        log('ignition', ut=self.sc.ut, engine=active.part.name, mass_kg=ship.mass)
        stage = 0
        ignition_ut = self.sc.ut
        initial_alt = norm(ship.position(self.frame))-self.radius
        last_log = ignition_ut-10
        pitch_profile = [(0, 88), (38, 88), (135, 82), (335, 74), (620, 63),
                         (960, 50), (1350, 37), (1950, 27), (3300, 19), (4600, 13)]
        observed_ascent = False
        while True:
            ut = self.sc.ut
            r, v = ship.position(self.frame), ship.velocity(self.frame)
            radius = norm(r)
            alt = radius-self.radius
            up = scale(r, 1/radius)
            vr = dot(v, up)
            vh = norm(reject(v, up))
            terrain_velocity = sub(v, cross(self.omega, r))
            speed = norm(terrain_velocity)
            mass = ship.mass
            thrust = active.available_thrust
            amax = max(1, thrust/mass)
            q = self.flight.dynamic_pressure if alt < 65_000 else 0
            if not observed_ascent and alt > initial_alt+35 and vr > 12 and ship.situation.name == 'flying':
                observed_ascent = True
                log('native_liftoff', ut=ut, altitude_m=alt, situation=ship.situation.name,
                    thrust_n=active.thrust, vertical_m_s=vr)
            if ut-ignition_ut > 22 and not observed_ascent:
                raise RuntimeError('No confirmed thrust and climb after ignition')
            if ut-ignition_ut > 650:
                raise RuntimeError('Ascent exceeded its guidance time budget')
            if alt > 30_000 and vr < -150 and vh < 7300:
                raise RuntimeError('Ascent flight path is descending prematurely')
            if not active.has_fuel:
                if stage >= 2:
                    raise RuntimeError('Service engine ran out during insertion')
                control.throttle = 0
                active.active = False
                sep = decs[3-stage]
                jettison = sep.decouple()
                log('native_staging', ut=ut, stage=stage, separated_id=jettison._object_id if jettison else None)
                time.sleep(.65)
                stage += 1
                active = next(e for e in ship.parts.engines if e.part.name == (SECOND if stage == 1 else SERVICE))
                active.active = True
                continue

            ap_alt, pe_alt = None, None
            if alt > 125_000:
                ap_alt, pe_alt = self.orbit.apoapsis_altitude, self.orbit.periapsis_altitude
                if pe_alt >= self.parking-15_000 and ap_alt >= self.parking-6_000:
                    control.throttle = 0
                    log('native_stable_orbit', ut=ut, apoapsis_m=ap_alt, periapsis_m=pe_alt,
                        relative_inclination_deg=math.degrees(self.orbit.relative_inclination(self.iss.orbit)),
                        mass_kg=mass, stage=stage)
                    if stage == 1:
                        active.active = False
                        jettison = decs[2].decouple()
                        log('native_service_separation', ut=self.sc.ut,
                            separated_id=jettison._object_id if jettison else None)
                        time.sleep(1.2)
                    return

            gravity = self.mu/radius**2
            horizontal = unit(cross(self.normal, up))
            across = unit(reject(self.normal, up))
            z, vz = dot(r, self.normal), dot(v, self.normal)
            cutoff_speed = math.sqrt(self.mu/radius)
            throttle = min(1., (41 if alt > 58_000 else 35)/amax)
            if q > 43_000:
                throttle *= clip(1-(q-43_000)/79_000, .69, 1)
            if alt < 42_000:
                pitch = math.radians(hermite_table(pitch_profile, speed))
                horizontal = unit(add(horizontal, scale(across, clip((-z/160-vz)/1000, -.14, .14))))
            else:
                blend = clip((alt-42_000)/20_000, 0, 1)
                wr = clip((self.parking-2500-alt)/132, -125, 770)
                effective = gravity-vh*vh/radius
                accel = effective + (wr-vr)/33
                pitch1 = math.radians(hermite_table(pitch_profile, speed))
                pitch2 = math.asin(clip(accel/max(2, amax*throttle), -.58, .54))
                pitch = pitch1*(1-blend)+pitch2*blend
                cross_accel = self.mu*z/radius**3 + (-z/120-vz)/40
                horizontal = unit(add(horizontal, scale(across, clip(cross_accel/max(2, amax*throttle), -.25, .25))))
                if alt > 163_000 and vh > cutoff_speed-310:
                    if alt >= self.parking-12_000:
                        high = self.radius+max(self.parking+8500,alt+5500)
                        insertion_speed = math.sqrt(self.mu*(2/radius-2/(radius+high)))
                        radial_target, radial_time = 0., 9.
                    else:
                        insertion_speed = cutoff_speed+4
                        radial_target, radial_time = clip((self.parking-alt)/80, 90, 120),12.
                    radial_accel = effective+(radial_target-vr)/radial_time
                    tangential_accel = clip((insertion_speed-vh)/8,-1.3,amax)
                    normal_accel = clip(cross_accel,-3.5,3.5)
                    demanded = add(add(scale(up,radial_accel),scale(unit(cross(self.normal,up)),tangential_accel)),
                                   scale(across,normal_accel))
                    self.attitude(demanded)
                    throttle = min(throttle, norm(demanded)/amax)
                    if angle(ship.direction(self.frame), demanded) > .23:
                        throttle = min(throttle,.013)
                    control.throttle = throttle
                    if ut-last_log >= 9:
                        log('insertion_trim',ut=ut,altitude_m=alt,vertical_m_s=vr,horizontal_m_s=vh,
                            cross_track_m=z,cross_track_speed_m_s=vz,throttle=throttle,
                            apoapsis_m=ap_alt,periapsis_m=pe_alt)
                        last_log=ut
                    time.sleep(.10)
                    continue
            desired = add(scale(up, math.sin(pitch)), scale(horizontal, math.cos(pitch)))
            if speed > 100 and q > 2200:
                prograde = scale(terrain_velocity, 1/speed)
                displacement = angle(desired, prograde)
                limit = math.radians(hermite_table([(2200, 26), (9000, 15), (25_000, 8), (65_000, 6)], q))
                if dot(desired,up) > dot(prograde,up):
                    limit *= 1.35
                if displacement > limit and dot(reject(prograde, up), horizontal) > .04:
                    desired = add(scale(prograde, math.cos(limit)),
                                  scale(unit(reject(desired, prograde)), math.sin(limit)))
            self.attitude(desired)
            control.throttle = throttle
            if ut-last_log >= 9:
                log('ascent', ut=ut, stage=stage, alt_m=round(alt), vr=round(vr), vh=round(vh),
                    surface_m_s=round(speed), q_pa=round(q), cross_m=round(z), mass_kg=round(mass),
                    pitch_deg=round(math.degrees(pitch), 1), throttle=round(throttle, 3),
                    actual_pitch_deg=round(90-math.degrees(angle(ship.direction(self.frame), up)), 1), thrust_n=round(active.thrust),
                    apoapsis_m=round(ap_alt) if ap_alt is not None else None,
                    periapsis_m=round(pe_alt) if pe_alt is not None else None)
                last_log = ut
            time.sleep(.10)

    def state(self):
        ut = self.sc.ut
        r, v = self.ship.position(self.frame), self.ship.velocity(self.frame)
        return ut, r, v, Orbit(r, v, self.mu)

    def service_engine(self):
        return next(e for e in self.ship.parts.engines if e.part.name == SERVICE)

    def service_delta_v(self):
        fuel_mass = sum(p.mass-p.dry_mass for p in self.ship.parts.all if p.name=='Rockomax32.BW')
        mass = self.ship.mass
        if fuel_mass >= mass:
            return 0.
        return self.service_engine().vacuum_specific_impulse*9.80665*math.log(mass/(mass-fuel_mass))

    def align(self, direction, degrees=2.0, timeout=65):
        direction = unit(direction)
        self.engage(direction)
        start = time.monotonic()
        while angle(self.ship.direction(self.frame), direction) > math.radians(degrees):
            if time.monotonic()-start > timeout:
                raise RuntimeError('Spacecraft did not settle on the requested inertial attitude')
            self.attitude(direction)
            time.sleep(.12)

    def impulse(self, dv, at=None, label='impulse', tolerance=.085):
        magnitude = norm(dv)
        if magnitude < tolerance:
            return
        self.control.rcs = False
        self.control.throttle = 0
        engine = self.service_engine()
        if not engine.has_fuel:
            raise RuntimeError('No service propellant for requested maneuver')
        engine.active = True
        axis = unit(dv)
        initial_accel = engine.available_thrust/self.ship.mass
        if initial_accel < .1:
            raise RuntimeError('Service engine has no available acceleration')
        burn_time = magnitude/initial_accel*.93
        if at is not None and at-self.sc.ut > burn_time/2+56:
            self.coast(at, burn_time/2+52)
        self.align(axis)
        if at is not None:
            while self.sc.ut < at-burn_time/2:
                time.sleep(.1)
        t0 = previous = self.sc.ut
        r = self.ship.position(self.frame)
        v0 = self.ship.velocity(self.frame)
        grav = scale(r, -self.mu/norm(r)**3)
        integrated = ZERO
        log('maneuver_start', name=label, ut=t0, target_ut=at, dv_m_s=dv, expected_s=burn_time)
        try:
            while True:
                ut = self.sc.ut
                r = self.ship.position(self.frame)
                v = self.ship.velocity(self.frame)
                g = scale(r, -self.mu/norm(r)**3)
                integrated = add(integrated, scale(add(grav, g), (ut-previous)/2))
                previous, grav = ut, g
                delivered = sub(sub(v, v0), integrated)
                remainder = sub(dv, delivered)
                along = dot(remainder, axis)
                if along <= tolerance:
                    break
                if not engine.has_fuel or ut-t0 > 3*burn_time+45:
                    raise RuntimeError(f'Service burn {label} interrupted, remaining {along:.1f} m/s')
                correction = reject(remainder, axis)
                desired = unit(add(axis, scale(correction, 1/max(60., along))))
                self.attitude(desired)
                error = angle(self.ship.direction(self.frame), desired)
                amax = engine.available_thrust/self.ship.mass
                self.control.throttle = clip(along/max(1.0, amax)/.6, .003, 1.) if error < .12 else 0.
                time.sleep(.08)
        finally:
            self.control.throttle = 0
        log('maneuver_end', name=label, ut=self.sc.ut, delivered_m_s=delivered,
            residual_m_s=norm(remainder), periapsis_m=self.orbit.periapsis_altitude,
            apoapsis_m=self.orbit.apoapsis_altitude)

    def make_phasing_orbit(self, start, orbit, station):
        delay, dv, loops, duration, periapsis = phasing_plan(orbit, station,
                                                            self.radius+self.atmosphere+20_000)
        nominal_return = start+delay+duration
        self.impulse(dv, start+delay, 'phasing_departure')
        now, _, _, new = self.state()
        next_turning_point = now+(self.orbit.time_to_periapsis if periapsis else self.orbit.time_to_apoapsis)
        loops_after = max(0, round((nominal_return-next_turning_point)/new.period))
        return_time = next_turning_point+loops_after*new.period
        log('phasing_coast', ut=now, planned_ut=return_time, requested_revolutions=loops,
            periapsis_m=self.orbit.periapsis_altitude, apoapsis_m=self.orbit.apoapsis_altitude)
        if self.orbit.periapsis_altitude < self.atmosphere+10_000:
            raise RuntimeError('Unsafe phasing orbit')
        self.coast(return_time, 155)

    def relative_orbits(self):
        start, r, v, orbit = self.state()
        pos, station = self.target_state(start)
        return start, r, v, orbit, pos, station

    def rendezvous(self):
        _, r, v, orbit, sr, station = self.relative_orbits()
        _, sv = station.at(0)
        if norm(sub(sr, r)) < 2200 and norm(sub(sv, v)) < 12:
            return
        floor = self.radius+self.atmosphere+18_000
        start, _, _, orbit, _, station = self.relative_orbits()
        direct = transfer_plan(orbit, station, floor, 8500)
        if direct is None or norm(direct[3])+norm(direct[4]) > 690:
            self.make_phasing_orbit(start, orbit, station)
            start, _, _, orbit, _, station = self.relative_orbits()
            direct = transfer_plan(orbit, station, floor, 6200)
        if direct is None:
            raise RuntimeError('No atmospheric-clearance-constrained rendezvous solution')
        _, delay, tof, dv, arrival_dv = direct
        arrive = start+delay+tof
        remaining_dv = self.service_delta_v()
        log('transfer_plan', ut=start, depart_ut=start+delay, arrival_ut=arrive,
            departure_m_s=norm(dv), arrival_m_s=norm(arrival_dv), available_m_s=remaining_dv)
        self.impulse(dv, start+delay, 'transfer_departure')
        left = arrive-self.sc.ut
        if left > 330:
            self.coast(self.sc.ut+left*.56)
            now, _, _, ref, _, target = self.relative_orbits()
            correct = now+73
            trim, arrival_dv = solution(ref, target, correct-now, arrive-correct, floor)
            log('midcourse_prediction', ut=now, arrival_ut=arrive, trim_m_s=norm(trim),
                braking_m_s=norm(arrival_dv))
            if norm(trim) > .45:
                self.impulse(trim, correct, 'transfer_trim')
        self.coast(arrive, 72)
        now, _, _, ref, _, target = self.relative_orbits()
        old_trim_time = now+22
        if arrive-old_trim_time > 25:
            try:
                trim, arrival_dv = solution(ref, target, old_trim_time-now, arrive-old_trim_time, floor)
                if norm(trim) < 95:
                    self.impulse(trim, old_trim_time, 'terminal_trim', .11)
            except ValueError:
                pass
        # Brake using the actual relative velocity predicted at the scheduled time.
        now, _, _, ref, _, target = self.relative_orbits()
        meet = max(arrive, now+25)
        rr, vr = ref.at(meet-now)
        rt, vt = target.at(meet-now)
        delta = sub(rt, rr)
        close = scale(unit(delta), min(9, max(0, (norm(delta)-1000)/140))) if norm(delta) > 1000 else ZERO
        braking = sub(add(vt, close), vr)
        self.impulse(braking, meet, 'rendezvous_braking', .09)
        now, r, v, _, sr, station = self.relative_orbits()
        _, sv = station.at(0)
        log('native_rendezvous', ut=now, separation_m=norm(sub(r,sr)), relative_m_s=norm(sub(v,sv)))

    def station_departure(self, rescue, station):
        self.bind(rescue)
        self.iss = station
        prox = Proximity(self,log)
        prox.prepare_rcs()
        began = self.sc.ut
        keep_attitude = self.ship.direction(self.frame)
        self.engage(keep_attitude)
        try:
            while True:
                t, r, v, sr, sv = prox.local_state()
                delta = sub(r,sr)
                distance = norm(delta)
                away = unit(delta)
                radial = dot(sub(v,sv),away)
                if distance > 88 and radial > .7:
                    log('native_safe_departure', ut=t, clearance_m=distance, outward_m_s=radial)
                    return
                if t-began > 110:
                    raise RuntimeError('Could not clear the station after separation')
                accel = scale(sub(scale(away, 2.1),sub(v,sv)),.45)
                prox.accelerate(accel)
                time.sleep(.18)
        finally:
            prox.stop()

    def descending_crossing(self, orb, height):
        goal = self.radius+height
        if norm(orb.at(0)[0]) <= goal:
            return 0
        low, high = 0, 0
        while high < orb.period+30:
            high += 25
            if norm(orb.at(high)[0]) < goal:
                for _ in range(25):
                    mid = (low+high)/2
                    if norm(orb.at(mid)[0]) > goal:
                        low = mid
                    else:
                        high = mid
                return high
            low = high
        raise RuntimeError('No predicted descending atmospheric interface')

    def reentry(self):
        crew_before = sorted(k.name for k in self.ship.crew)
        if set(crew_before) != CREW:
            raise RuntimeError('Refusing rescue reentry without all three assigned crew')
        if self.ship.situation.name in {'landed','splashed'}:
            self.recover(crew_before)
            return
        engines = [e for e in self.ship.parts.engines if e.part.name == SERVICE]
        jettison = None
        if engines:
            if self.orbit.periapsis_altitude >= 73_000:
                now, _, _, ref = self.state()
                when = now+90
                r, v = ref.at(when-now)
                radius = norm(r)
                tangent = unit(reject(v,unit(r)))
                a = (radius+self.radius+51_000)/2
                retro = sub(scale(tangent,math.sqrt(self.mu*(2/radius-1/a))),v)
                self.impulse(retro,when,'rescue_deorbit',.06)
            if not 34_000 < self.orbit.periapsis_altitude < 73_000:
                raise RuntimeError(f'Deorbit periapsis out of entry corridor: {self.orbit.periapsis_altitude}')
            now, _, _, ref = self.state()
            entry_ut = now+self.descending_crossing(ref,self.atmosphere+7_500)
            self.coast(entry_ut,18)
            r, v = self.ship.position(self.frame),self.ship.velocity(self.frame)
            retrograde = scale(sub(v,cross(self.omega,r)),-1)
            self.align(retrograde,5)
            self.control.throttle = 0
            engines[0].active = False
            jettison = self.separations()[1].decouple()
            time.sleep(1.1)
            self.bind(self.sc.active_vessel)
        else:
            entry_ut = self.sc.ut
            r, v = self.ship.position(self.frame),self.ship.velocity(self.frame)
            retrograde = scale(sub(v,cross(self.omega,r)),-1)
        if set(k.name for k in self.ship.crew) != CREW:
            raise RuntimeError('Rescue capsule is no longer the active crew vessel after stage separation')
        shield, = [p for p in self.ship.parts.all if p.name == 'HeatShield2']
        chutes = self.ship.parts.parachutes
        if len(chutes) < 3:
            raise RuntimeError('Rescue capsule is missing its descent parachutes')
        armed = any(chute.state.name != 'stowed' for chute in chutes)
        if not armed:
            for chute in chutes:
                chute.deploy_altitude = 2200
                chute.deploy_min_pressure = .055
        log('native_entry_capsule',ut=self.sc.ut,vessel_id=self.ship._object_id,
            jettisoned_id=jettison._object_id if jettison else None, crew=crew_before,
            heat_shield=shield.name, parachutes=len(chutes))
        flight = self.ship.flight(self.earth.reference_frame)
        if not armed:
            self.engage(retrograde)
        last_log = -1e6
        in_atmosphere = False
        warp = 0
        try:
            while self.ship.situation.name not in {'landed','splashed'}:
                t = self.sc.ut
                if t-entry_ut > 2900:
                    raise RuntimeError('Entry did not reach a safe native landing or splashdown')
                r, v = self.ship.position(self.frame),self.ship.velocity(self.frame)
                alt, radar = flight.mean_altitude,flight.surface_altitude
                ground = sub(v,cross(self.omega,r))
                speed = norm(ground)
                if not armed:
                    self.attitude(scale(ground,-1))
                if alt < self.atmosphere and not in_atmosphere:
                    in_atmosphere = True
                    log('native_atmospheric_entry',ut=t,altitude_m=alt,speed_m_s=speed,crew=crew_before)
                if not armed and speed < 295 and radar < 10_000 and radar > 175:
                    for chute in chutes:
                        chute.arm()
                    armed = True
                    self.ap.disengage()
                    log('native_descent_chutes_armed',ut=t,radar_m=radar,speed_m_s=speed)
                opened = sum(c.state.name == 'deployed' for c in chutes) if armed else 0
                wanted = 2 if opened >= 3 and radar > 290 else 0
                if wanted != warp:
                    self.sc.physics_warp_factor = wanted
                    warp = wanted
                if t-last_log > 18:
                    log('entry_telemetry',ut=t,altitude_m=round(alt),radar_m=round(radar),
                        speed_m_s=round(speed,1), shield_skin_k=round(shield.skin_temperature),
                        shield_remaining=shield.resources.amount('Ablator'), parachutes_full=opened)
                    last_log=t
                time.sleep(.22)
        finally:
            self.sc.physics_warp_factor = 0
        self.recover(crew_before)

    def recover(self, crew_before):
        roster = sorted(k.name for k in self.ship.crew)
        if roster != crew_before or set(roster) != CREW or not self.ship.recoverable:
            raise RuntimeError('Native Earth touchdown is missing the full recoverable rescue roster')
        ship_id = self.ship._object_id
        flight = self.ship.flight(self.earth.reference_frame)
        log('native_safe_touchdown',ut=self.sc.ut,situation=self.ship.situation.name,
            vessel_id=ship_id, crew=roster, lat=flight.latitude,lon=flight.longitude)
        self.finish()
        self.ship.recover()
        for _ in range(120):
            ids = {p._object_id for p in self.sc.vessels}
            if ship_id not in ids and self.iss._object_id in ids:
                log('native_recovered',ut=self.sc.ut,vessel_id=ship_id,crew=roster,
                    roster_status={k:self.sc.get_kerbal(k).roster_status.name for k in roster})
                return
            time.sleep(.25)
        raise RuntimeError('Native recovery removal was not confirmed')

    def finish(self):
        try:
            self.control.throttle = 0
            zero_translation(self.control)
            self.control.rcs = False
            self.ap.disengage()
        except RuntimeError:
            # Native recovery or docking can retire the active control reference.
            pass


def main():
    config = Path(os.environ.get('SELENE_SANDBOX_CONFIG', Path.cwd() / 'sandbox.json')).resolve()
    api = runpy.run_path(str(config.parent / 'public/terminal.py'))
    _, marker, port = api['config'](config)
    archive = config.parent / 'public/dependencies/krpc-python-0.5.4.zip'
    sys.path.insert(0, str(archive) + '/krpc-0.5.4')
    import krpc
    socket.setdefaulttimeout(500)
    with krpc.connect(name='SELENE autonomous rescue', address='127.0.0.1',
                      rpc_port=port, stream_port=None) as conn:
        sc = api['verify'](conn, marker)
        if conn.krpc.current_game_scene.name != 'flight':
            raise RuntimeError('Place the frozen vehicle on its launch site first')
        guidance = Guidance(conn, sc)
        try:
            if guidance.ship.situation.name == 'pre_launch':
                guidance.ascent()
            occupied = set(k.name for k in guidance.ship.crew)
            if guidance.docked_pair is not None:
                prox = Proximity(guidance,log)
                rescue, station = prox.transfer_and_undock(guidance.ship,*guidance.docked_pair)
                guidance.station_departure(rescue,station)
            elif occupied != CREW:
                if occupied or guidance.ship.orbit.periapsis_altitude < guidance.atmosphere+12_000:
                    raise RuntimeError('The uncrewed rescue vessel needs a stable atmospheric-clearance orbit')
                log('native_rendezvous_start_orbit',ut=sc.ut,vessel_id=guidance.ship._object_id,
                    apoapsis_m=guidance.orbit.apoapsis_altitude,periapsis_m=guidance.orbit.periapsis_altitude,
                    relative_inclination_deg=math.degrees(guidance.orbit.relative_inclination(guidance.iss.orbit)))
                guidance.rendezvous()
                prox = Proximity(guidance,log)
                docking = prox.docking()
                rescue, station = prox.transfer_and_undock(*docking)
                guidance.station_departure(rescue,station)
            elif guidance.ship.situation.name in {'orbiting','sub_orbital'}:
                now = sc.ut
                station_r = guidance.iss.orbit.position_at(now,guidance.frame)
                if norm(sub(guidance.ship.position(guidance.frame),station_r)) < 88:
                    guidance.station_departure(guidance.ship,guidance.iss)
            guidance.reentry()
        finally:
            guidance.finish()


if __name__ == '__main__':
    main()
