import json
import math
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import krpc

G0 = 9.80665
TARGETS = {'Valentina Kerman', 'Bill Kerman', 'Bob Kerman'}


def log(event, **data):
    print(json.dumps({'event': event, 'time': time.time(), **data}, ensure_ascii=False, default=str), flush=True)


def vadd(a, b): return tuple(x + y for x, y in zip(a, b))
def vsub(a, b): return tuple(x - y for x, y in zip(a, b))
def vmul(a, s): return tuple(x * s for x in a)
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def norm(a): return math.sqrt(max(0.0, dot(a, a)))
def unit(a):
    n = norm(a)
    return (0.0, 0.0, 0.0) if n < 1e-12 else vmul(a, 1.0/n)
def clamp(x, lo=0.0, hi=1.0): return min(hi, max(lo, x))
def wrap(x): return (x + math.pi) % (2*math.pi) - math.pi
def cap(a, m):
    n = norm(a)
    return a if n <= m or n < 1e-9 else vmul(a, m/n)
def angle(a, b): return math.acos(clamp(dot(unit(a), unit(b)), -1.0, 1.0))


class Mission:
    def __init__(self):
        self.conn = krpc.connect(name='SELENE-rescue-autopilot', address='127.0.0.1', rpc_port=50000, stream_port=50001)
        self.sc = self.conn.space_center
        self.v = self.sc.active_vessel
        self.b = self.v.orbit.body
        self.frame = self.b.non_rotating_reference_frame
        self.mu = self.b.gravitational_parameter
        self.radius = self.b.equatorial_radius
        self.ap = self.v.auto_pilot
        self.control = self.v.control
        self.stage_state = 'lower'
        self.last_log = 0
        log('connected', vessel=self.v.name, ut=self.sc.ut, mass=self.v.mass)

    def refresh(self):
        self.v = self.sc.active_vessel
        self.ap = self.v.auto_pilot
        self.control = self.v.control
        return self.v

    def engines(self, name=None):
        result = []
        for e in self.v.parts.engines:
            if name is None or e.part.name == name:
                result.append(e)
        return result

    def active_thrust(self):
        return sum(e.thrust for e in self.engines() if e.active)

    def max_thrust(self):
        engines = [e for e in self.engines() if e.active]
        if not engines:
            engines = self.engines('liquidEngine2-2.v2')
        return sum(e.max_vacuum_thrust for e in engines)

    def set_attitude_inertial(self, direction):
        self.ap.reference_frame = self.frame
        self.ap.target_direction = unit(direction)
        self.ap.engage()

    def stop(self):
        try: self.control.throttle = 0
        except Exception: pass
        try:
            self.control.forward = self.control.right = self.control.up = 0
            self.control.rcs = False
        except Exception: pass

    def wait_until(self, ut, label='wait'):
        if ut <= self.sc.ut:
            return
        log(label, from_ut=self.sc.ut, to_ut=ut, wait_s=ut-self.sc.ut)
        self.sc.warp_to(ut)
        while self.sc.ut < ut:
            time.sleep(0.05)

    def launch_window(self):
        iss = next(x for x in self.sc.vessels if x.name == 'ISS')
        o = iss.orbit
        t = self.sc.ut
        samples = []
        for i in range(73):
            tt = t + o.period * i / 72
            p = o.position_at(tt, self.frame)
            samples.append((p[1], tt))
        _, peak_t = max(samples)
        lo = peak_t - o.period/72
        hi = peak_t + o.period/72
        for _ in range(45):
            m1 = lo + (hi-lo)/3
            m2 = hi - (hi-lo)/3
            if o.position_at(m1, self.frame)[1] < o.position_at(m2, self.frame)[1]:
                lo = m1
            else:
                hi = m2
        peak = o.position_at((lo+hi)/2, self.frame)
        site = self.v.position(self.frame)
        # In this save the inertial site vector rotates about -Y as UT increases.
        theta = -math.atan2(dot(cross(site, peak), (0, 1, 0)), dot(site, peak)-site[1]*peak[1])
        theta %= 2*math.pi
        dt = theta / self.b.rotational_speed
        # If a previous attempt stopped just after this window, use the still tightly aligned pad.
        if theta > 2*math.pi-0.03:
            theta = 0.0
            dt = 3.0
        elif dt < 20:
            dt += self.b.rotational_period
        launch_ut = t + dt
        c, s = math.cos(theta), math.sin(theta)
        predicted = (c*site[0]-s*site[2], site[1], s*site[0]+c*site[2])
        log('launch_window', launch_ut=launch_ut, wait_s=dt, alignment_error=angle(predicted, peak), peak=peak)
        return launch_ut

    def lower_fuel(self):
        amount = 0.0
        for p in self.v.parts.all:
            if p.name in ('Size3LargeTank', 'Size3To2Adapter.v2'):
                try: amount += p.resources.amount('LiquidFuel')
                except Exception: pass
        return amount

    def stage_lower(self):
        self.control.throttle = 0
        for e in self.engines('Size3EngineCluster'):
            e.active = False
        decs = [d for d in self.v.parts.decouplers if d.part.name == 'Decoupler.2']
        if not decs:
            self.stage_state = 'upper'
            return
        # The lower staging decoupler is the lowest one on the vessel.
        decs.sort(key=lambda d: d.part.position(self.v.reference_frame)[1])
        log('stage_lower', ut=self.sc.ut, altitude=self.v.flight(self.b.reference_frame).mean_altitude)
        decs[0].decouple()
        time.sleep(2)
        self.refresh()
        self.control.activate_next_stage()
        for e in self.engines('liquidEngine2-2.v2'):
            e.active = True
        self.stage_state = 'upper'
        self.ap = self.v.auto_pilot
        self.ap.reference_frame = self.v.surface_reference_frame
        self.ap.engage()

    def launch(self):
        prelaunch = 'pre_launch' in str(self.v.situation).lower()
        if prelaunch:
            launch_ut = self.launch_window()
            self.wait_until(launch_ut-2, 'wait_launch_window')
            while self.sc.ut < launch_ut:
                time.sleep(0.02)
            for e in self.engines('Size3EngineCluster'):
                e.active = True
            for e in self.engines('liquidEngine2-2.v2'):
                e.active = False
            self.control.sas = False
            self.ap.reference_frame = self.v.surface_reference_frame
            self.ap.target_pitch_and_heading(90, 90)
            self.ap.engage()
            self.control.activate_next_stage()
            self.control.throttle = 1
            log('ignition', ut=self.sc.ut, mass=self.v.mass)
        else:
            self.stage_state = 'lower' if any(p.name == 'Size3EngineCluster' for p in self.v.parts.all) else 'upper'
            self.ap.reference_frame = self.v.surface_reference_frame
            self.ap.engage()
            log('ascent_resumed', ut=self.sc.ut, mass=self.v.mass, stage=self.stage_state,
                apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)
        cutoff = False
        last = time.time()
        while not cutoff:
            self.refresh()
            f = self.v.flight(self.b.reference_frame)
            alt = f.mean_altitude
            speed = f.speed
            o = self.v.orbit
            if self.stage_state == 'lower' and self.lower_fuel() < 1.0:
                self.stage_lower()
                continue
            if alt < 1200:
                pitch = 90.0
            else:
                # A smooth RSS gravity turn, reaching horizontal flight above the atmosphere.
                profile = [(1200,90),(5000,76),(12000,64),(25000,50),(45000,34),(70000,20),(100000,5),(140000,0)]
                pitch = 0
                for (a0,p0),(a1,p1) in zip(profile, profile[1:]):
                    if alt <= a1:
                        pitch = p0 + (p1-p0)*clamp((alt-a0)/(a1-a0))
                        break
            self.ap.target_pitch_and_heading(pitch, 90)
            # Avoid excessive dynamic pressure and limiting structural acceleration.
            thrust = max(1.0, self.max_thrust())
            mass = max(1.0, self.v.mass)
            throttle_acc = clamp((28.0*mass)/thrust)
            q = f.dynamic_pressure
            throttle_q = 1.0 if q < 28000 else clamp(1.0-(q-28000)/12000, 0.15, 1.0)
            self.control.throttle = min(throttle_acc, throttle_q)
            if o.apoapsis_altitude > 225000 and alt > 55000:
                cutoff = True
                self.control.throttle = 0
            if time.time()-last > 5:
                log('ascent', ut=self.sc.ut, alt=alt, speed=speed, pitch=pitch, apo=o.apoapsis_altitude,
                    peri=o.periapsis_altitude, mass=self.v.mass, q=q, throttle=self.control.throttle, stage=self.stage_state)
                last = time.time()
            if alt > 250000 or (o.periapsis_altitude > 180000):
                break
            time.sleep(0.08)
        self.stop()
        log('ascent_cutoff', ut=self.sc.ut, apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)

    def execute_node(self, node, label='node'):
        self.refresh()
        for e in self.engines('liquidEngine2-2.v2'):
            if self.stage_state == 'upper': e.active = True
        dv = node.remaining_delta_v
        thrust = max(1000.0, self.max_thrust())
        isp = 350 if self.stage_state == 'upper' else 315
        mdot = thrust/(isp*G0)
        burn_time = self.v.mass/mdot * (1-math.exp(-abs(dv)/(isp*G0)))
        start = node.ut - burn_time/2
        initial_burn = node.remaining_burn_vector(self.frame)
        log('node_plan', label=label, ut=self.sc.ut, node_ut=node.ut, dv=dv, burn_time=burn_time)
        self.set_attitude_inertial(node.direction(self.frame))
        self.wait_until(max(self.sc.ut, start-2), 'node_coast_'+label)
        last = time.time()
        no_fuel_since = None
        while True:
            self.refresh()
            burn = node.remaining_burn_vector(self.frame)
            remaining = norm(burn)
            if remaining < 0.35 or dot(initial_burn, burn) <= 0:
                break
            if self.sc.ut > node.ut + burn_time + 90:
                self.control.throttle = 0
                raise RuntimeError('node burn timeout: '+label)
            direction = unit(burn)
            self.set_attitude_inertial(direction)
            if self.sc.ut >= start:
                alignment = dot(unit(self.v.direction(self.frame)), direction)
                if alignment > 0.998:
                    thrust_now = max(1000.0, self.max_thrust())
                    self.control.throttle = clamp(remaining*self.v.mass/thrust_now*1.5, 0.005, 1.0)
                    if self.active_thrust() < 1.0 and self.sc.ut > start+1:
                        if no_fuel_since is None: no_fuel_since = time.time()
                        if time.time()-no_fuel_since > 2:
                            self.control.throttle = 0
                            raise RuntimeError('engine produced no thrust during node: '+label)
                    else:
                        no_fuel_since = None
                else:
                    self.control.throttle = 0
            if time.time()-last > 5:
                log('node_burn', label=label, remaining=remaining, throttle=self.control.throttle,
                    thrust=self.active_thrust(), alignment=dot(unit(self.v.direction(self.frame)), direction),
                    apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)
                last = time.time()
            time.sleep(0.01)
        self.control.throttle = 0
        try: node.remove()
        except Exception: pass
        log('node_complete', label=label, ut=self.sc.ut, residual=remaining,
            apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)

    def circularize(self):
        self.refresh()
        o = self.v.orbit
        r = self.radius + o.apoapsis_altitude
        va = math.sqrt(self.mu*(2/r-1/o.semi_major_axis))
        dv = math.sqrt(self.mu/r)-va
        node = self.control.add_node(self.sc.ut+o.time_to_apoapsis, prograde=dv)
        self.execute_node(node, 'circularize')
        if any(p.name == 'Size3EngineCluster' for p in self.v.parts.all):
            self.stage_lower()
        self.stop()

    def transfer_to_radius(self, r2, label):
        self.refresh()
        o = self.v.orbit
        r1 = norm(self.v.position(self.frame))
        dv1 = math.sqrt(self.mu/r1)*(math.sqrt(2*r2/(r1+r2))-1)
        node = self.control.add_node(self.sc.ut+60, prograde=dv1)
        self.execute_node(node, label+'_depart')
        self.refresh()
        o = self.v.orbit
        at_peri = r2 < r1
        dt = o.time_to_periapsis if at_peri else o.time_to_apoapsis
        dv2 = math.sqrt(self.mu/r2)*(1-math.sqrt(2*r1/(r1+r2)))
        node = self.control.add_node(self.sc.ut+dt, prograde=dv2)
        self.execute_node(node, label+'_arrive')

    def match_planes(self):
        for attempt in range(2):
            self.refresh()
            t = self.sc.ut
            o = self.v.orbit
            to = self.target_orbit()
            r = self.v.position(self.frame)
            vel = self.v.velocity(self.frame)
            hc = unit(cross(r, vel))
            ht = unit(cross(to.position_at(t, self.frame), to.position_at(t+5, self.frame)))
            delta = angle(hc, ht)
            if delta < math.radians(0.03):
                log('planes_matched', residual_deg=math.degrees(delta))
                return
            intersection = unit(cross(hc, ht))
            choices = []
            for candidate in (intersection, vmul(intersection, -1)):
                a = math.atan2(dot(hc, cross(r, candidate)), dot(r, candidate)) % (2*math.pi)
                choices.append(a*o.period/(2*math.pi))
            dt = min(x for x in choices if x > 30) if any(x > 30 for x in choices) else min(choices)+o.period
            for _ in range(5):
                node_t = t+dt
                value = dot(o.position_at(node_t, self.frame), ht)
                deriv = (dot(o.position_at(node_t+1, self.frame), ht)-dot(o.position_at(node_t-1, self.frame), ht))/2
                if abs(deriv) < 1e-6: break
                dt -= value/deriv
            node_t = t+dt
            rn = o.position_at(node_t, self.frame)
            sign = -1 if dot(ht, cross(rn, hc)) > 0 else 1
            speed = math.sqrt(self.mu/norm(rn))
            node = self.control.add_node(node_t, prograde=speed*(math.cos(delta)-1), normal=sign*speed*math.sin(delta))
            log('plane_change_plan', ut=t, node_ut=node_t, delta_deg=math.degrees(delta), normal_dv=sign*speed*math.sin(delta))
            self.execute_node(node, 'plane_match')
        self.refresh()
        t = self.sc.ut
        to = self.target_orbit()
        hc = unit(cross(self.v.position(self.frame), self.v.velocity(self.frame)))
        ht = unit(cross(to.position_at(t, self.frame), to.position_at(t+5, self.frame)))
        log('plane_match_final', residual_deg=math.degrees(angle(hc, ht)))

    def target_orbit(self):
        iss = next(x for x in self.sc.vessels if x.name == 'ISS')
        return iss.orbit

    def rendezvous_departure(self, r2):
        self.refresh()
        o1, o2 = self.v.orbit, self.target_orbit()
        r1 = self.radius + (o1.apoapsis_altitude+o1.periapsis_altitude)/2
        th = math.pi*math.sqrt(((r1+r2)/2)**3/self.mu)
        n1, n2 = 2*math.pi/o1.period, 2*math.pi/o2.period
        t = self.sc.ut
        p1 = o1.position_at(t, self.frame)
        p2 = o2.position_at(t, self.frame)
        h = unit(cross(p1, self.v.velocity(self.frame)))
        alpha = math.atan2(dot(h, cross(p1, p2)), dot(p1, p2))
        required = wrap(math.pi-n2*th)
        rate = n2-n1
        candidates = []
        for k in range(-1000, 1001):
            dt = (required-alpha+2*math.pi*k)/rate
            if dt > 120: candidates.append(dt)
        dt = min(candidates)
        for _ in range(6):
            depart = t+dt
            a = o1.position_at(depart, self.frame)
            desired = vmul(a, -1)
            actual = o2.position_at(depart+th, self.frame)
            err = math.atan2(dot(h, cross(desired, actual)), dot(desired, actual))
            dt -= wrap(err)/rate
        log('phasing_solution', depart_ut=t+dt, wait_s=dt, transfer_s=th, initial_alpha=alpha)
        return t+dt, th, r1

    def rendezvous_transfer(self):
        target_r = norm(self.target_orbit().position_at(self.sc.ut, self.frame))
        depart, th, r1 = self.rendezvous_departure(target_r)
        dv1 = math.sqrt(self.mu/r1)*(math.sqrt(2*target_r/(r1+target_r))-1)
        self.refresh()
        node = self.control.add_node(depart, prograde=dv1)
        self.execute_node(node, 'rendezvous_depart')
        self.refresh()
        o = self.v.orbit
        dv2 = math.sqrt(self.mu/target_r)*(1-math.sqrt(2*r1/(r1+target_r)))
        arrival_dt = o.time_to_periapsis if target_r < r1 else o.time_to_apoapsis
        node = self.control.add_node(self.sc.ut+arrival_dt, prograde=dv2)
        self.execute_node(node, 'rendezvous_arrive')

    def relative_state(self):
        t = self.sc.ut
        to = self.target_orbit()
        oo = self.v.orbit
        # Use the same ephemeris convention for both vehicles; this avoids mixing
        # surface-relative telemetry with inertial target ephemeris during docking.
        p = oo.position_at(t, self.frame)
        vel = vmul(vsub(oo.position_at(t+0.25, self.frame), oo.position_at(t-0.25, self.frame)), 2.0)
        tp = to.position_at(t, self.frame)
        tv = vmul(vsub(to.position_at(t+0.25, self.frame), to.position_at(t-0.25, self.frame)), 2.0)
        return vsub(tp, p), vsub(tv, vel), tp, tv

    def close_rendezvous(self):
        self.refresh()
        self.control.throttle = 0
        self.control.rcs = False
        for e in self.engines('liquidEngine2-2.v2'): e.active = True
        start = self.sc.ut
        last = 0
        while self.sc.ut-start < 1200:
            rel, rv, _, _ = self.relative_state()
            dist = norm(rel)
            if dist < 300:
                self.control.throttle = 0
                log('close_rendezvous_complete', distance=dist, relative_speed=norm(rv))
                return
            max_speed = clamp(dist/150, 2, 25)
            desired = vmul(unit(rel), max_speed)
            acc = cap(vmul(vsub(desired, rv), 0.3), 4.0)
            if norm(acc) < 0.015:
                self.control.throttle = 0
                time.sleep(0.1)
                continue
            self.set_attitude_inertial(acc)
            alignment = dot(unit(self.v.direction(self.frame)), unit(acc))
            if alignment > 0.998:
                thrust = max(1000.0, self.max_thrust())
                self.control.throttle = clamp(norm(acc)*self.v.mass/thrust, 0.005, 1)
            else:
                self.control.throttle = 0
            if self.sc.ut-last > 20:
                log('close_rendezvous', distance=dist, relative_speed=norm(rv), command_speed=max_speed,
                    alignment=alignment, thrust=self.active_thrust(), throttle=self.control.throttle)
                last = self.sc.ut
            time.sleep(0.1)
        self.control.throttle = 0
        raise RuntimeError('close rendezvous timeout')

    def docking_ports(self):
        iss = next(x for x in self.sc.vessels if x.name == 'ISS')
        own = next(d for d in self.v.parts.docking_ports if d.part.name == 'dockingPort2')
        candidates = []
        for d in iss.parts.docking_ports:
            if d.part.name == 'dockingPort2' and 'ready' in str(d.state).lower():
                candidates.append(d)
        if not candidates:
            raise RuntimeError('ISS size1 dockingPort2 not ready')
        target = min(candidates, key=lambda d: norm(vsub(d.part.position(self.frame), own.part.position(self.frame))))
        return own, target

    def dock(self):
        self.refresh()
        self.stop()
        self.control.rcs = True
        own, target = self.docking_ports()
        log('docking_ports_acquired', own_state=str(own.state), target_state=str(target.state))
        standoff = 30.0
        start = self.sc.ut
        last = 0
        while self.sc.ut-start < 1800:
            self.refresh()
            rel, rv, _, tv = self.relative_state()
            own, target = self.docking_ports()
            if 'docked' in str(own.state).lower():
                self.stop()
                log('native_docked', ut=self.sc.ut, state=str(own.state))
                return
            op = own.part.position(self.frame)
            tp = target.part.position(self.frame)
            out = unit(target.direction(self.frame))
            self.set_attitude_inertial(vmul(out, -1))
            desired_pos = vadd(tp, vmul(out, standoff))
            error = vsub(desired_pos, op)
            speed_limit = 0.6 if standoff >= 30 else (0.25 if standoff >= 8 else 0.12)
            desired_rv = cap(vmul(error, 0.12), speed_limit)
            acc = vmul(vsub(desired_rv, rv), 0.8)
            local = self.sc.transform_direction(acc, self.frame, self.v.reference_frame)
            align = dot(unit(own.direction(self.frame)), vmul(out, -1))
            gain = clamp((align-0.985)/0.014)
            self.control.right = clamp(local[0]*2, -1, 1)*gain
            self.control.forward = clamp(local[1]*2, -1, 1)*gain
            self.control.up = clamp(local[2]*2, -1, 1)*gain
            if self.sc.ut-last > 10:
                log('docking', standoff=standoff, port_error=norm(error), relative_speed=norm(rv), align=align,
                    local_command=local, own_state=str(own.state), target_state=str(target.state))
                last = self.sc.ut
            if norm(error) < max(0.4, standoff*0.04) and norm(rv) < max(0.15, speed_limit*0.5):
                if standoff > 30: standoff = 30.0
                elif standoff > 8: standoff = 8.0
                elif standoff > 0: standoff = 0.0
            time.sleep(0.06)
        self.stop()
        raise RuntimeError('docking timeout')

    def transfer_crew(self):
        self.refresh()
        self.stop()
        pod = next(p for p in self.v.parts.all if p.name == 'mk1-3pod')
        log('crew_before', vessel=self.v.name, crew=[c.name for c in self.v.crew],
            pod_crew=[c.name for c in pod.crew])
        for name in ['Valentina Kerman', 'Bill Kerman', 'Bob Kerman']:
            member = next(c for c in self.v.crew if c.name == name)
            self.sc.transfer_crew(member, pod)
            time.sleep(0.5)
            log('crew_transferred', name=name, pod_crew=[c.name for c in pod.crew])
        self.refresh()
        pod = next(p for p in self.v.parts.all if p.name == 'mk1-3pod')
        if not TARGETS.issubset({c.name for c in pod.crew}):
            raise RuntimeError('crew transfer verification failed')
        log('crew_transfer_verified', pod_crew=[c.name for c in pod.crew])

    def undock_and_deorbit(self):
        self.refresh()
        own = next(d for d in self.v.parts.docking_ports if d.part.name == 'dockingPort2')
        own.undock()
        time.sleep(2)
        # Find the rescue vessel by its three rescued crew, then make it active.
        rescue = None
        for v in self.sc.vessels:
            try:
                if TARGETS.issubset({c.name for c in v.crew}) and v.name != 'ISS': rescue = v
            except Exception: pass
        if rescue is None:
            rescue = self.sc.active_vessel
        self.sc.active_vessel = rescue
        self.refresh()
        log('native_undocked', vessel=self.v.name, crew=[c.name for c in self.v.crew])
        self.control.rcs = True
        own = next(d for d in self.v.parts.docking_ports if d.part.name == 'dockingPort2')
        self.control.forward = -0.35
        time.sleep(6)
        self.control.forward = 0
        self.control.rcs = False
        # Deorbit once clear of the station.
        self.wait_until(self.sc.ut+90, 'safe_separation_drift')
        self.refresh()
        r = norm(self.v.position(self.frame))
        rp = self.radius+25000
        dv = math.sqrt(self.mu/r)*(math.sqrt(2*rp/(r+rp))-1)
        node = self.control.add_node(self.sc.ut+60, prograde=dv)
        self.execute_node(node, 'deorbit')
        self.refresh()
        decs = [d for d in self.v.parts.decouplers if d.part.name == 'Decoupler.2']
        if decs:
            decs[0].decouple()
            time.sleep(2)
            self.refresh()
        log('return_capsule_separated', vessel=self.v.name, mass=self.v.mass, crew=[c.name for c in self.v.crew],
            apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)

    def reenter(self):
        self.refresh()
        self.stop()
        deployed = False
        drogued = False
        last = 0
        while True:
            self.refresh()
            f = self.v.flight(self.b.reference_frame)
            situation = str(self.v.situation).lower()
            if 'landed' in situation or 'splashed' in situation:
                self.stop()
                log('native_recovery_ready', situation=str(self.v.situation), vessel=self.v.name,
                    crew=[c.name for c in self.v.crew], latitude=f.latitude, longitude=f.longitude)
                return
            self.ap.reference_frame = self.b.reference_frame
            self.ap.target_direction = f.retrograde
            self.ap.engage()
            alt = f.mean_altitude
            if not drogued and alt < 20000 and f.speed < 700 and f.vertical_speed < 0:
                for p in self.v.parts.parachutes:
                    if p.part.name == 'radialDrogue':
                        try: p.deploy()
                        except Exception as e: log('drogue_error', error=str(e))
                drogued = True
                log('drogues_deployed', alt=alt, speed=f.speed)
            if not deployed and alt < 6500 and f.speed < 260 and f.vertical_speed < 0:
                for p in self.v.parts.parachutes:
                    if p.part.name == 'parachuteRadial':
                        try: p.deploy()
                        except Exception as e: log('parachute_error', error=str(e))
                deployed = True
                log('parachutes_deployed', alt=alt, speed=f.speed)
            if self.sc.ut-last > 30:
                log('reentry', ut=self.sc.ut, alt=alt, speed=f.speed, vertical_speed=f.vertical_speed,
                    situation=str(self.v.situation), crew=[c.name for c in self.v.crew])
                last = self.sc.ut
            time.sleep(0.15)

    def run(self):
        prelaunch = 'pre_launch' in str(self.v.situation).lower()
        own_ports = [d for d in self.v.parts.docking_ports if d.part.name == 'dockingPort2']
        docked = any('docked' in str(d.state).lower() for d in own_ports)
        t = self.sc.ut
        distance = norm(vsub(self.target_orbit().position_at(t, self.frame), self.v.position(self.frame)))
        if prelaunch:
            self.launch()
            self.circularize()
            log('stable_orbit', apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude,
                inclination=self.v.orbit.inclination)
            self.match_planes()
            self.transfer_to_radius(self.radius+300000, 'parking_up')
            self.rendezvous_transfer()
        elif not docked and distance >= 100000:
            if any(p.name == 'Size3EngineCluster' for p in self.v.parts.all) or self.v.orbit.periapsis_altitude < 80000:
                self.launch()
                self.circularize()
            self.stage_state = 'upper'
            log('orbit_resume', distance=distance, apo=self.v.orbit.apoapsis_altitude, peri=self.v.orbit.periapsis_altitude)
            self.match_planes()
            mean_radius = (self.v.orbit.apoapsis+self.v.orbit.periapsis)/2
            if abs(mean_radius-(self.radius+300000)) > 30000:
                self.transfer_to_radius(self.radius+300000, 'parking_resume')
            self.rendezvous_transfer()
        if not docked:
            self.close_rendezvous()
            self.dock()
        self.transfer_crew()
        self.undock_and_deorbit()
        self.reenter()
        log('mission_complete')


def main():
    mission = None
    try:
        mission = Mission()
        mission.run()
    except Exception as e:
        if mission is not None: mission.stop()
        log('fatal', error=repr(e), traceback=traceback.format_exc())
        raise


if __name__ == '__main__':
    main()
