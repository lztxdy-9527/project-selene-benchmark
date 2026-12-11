"""Native proximity operations, docking and crew transfer."""
import math
import time

from astro import add, angle, clip, cross, dot, norm, reject, scale, sub, unit

POD = 'mk1-3pod'
PORT = 'dockingPort2'
CREW_SOURCES = {'Valentina Kerman': 'mk2LanderCabin.v2', 'Bill Kerman': 'mk2LanderCabin.v2',
                'Bob Kerman': 'cupola'}
ZERO = (0., 0., 0.)


class UnstableStation(RuntimeError):
    pass


def zero_translation(control):
    control.right = 0
    control.up = 0
    control.forward = 0


def native_docked(port):
    try:
        return port.state.name == 'docked' and port.docked_part is not None
    except RuntimeError:
        return False


class Proximity:
    def __init__(self, guidance, log):
        self.g = guidance
        self.log = log
        self.ship = guidance.ship
        self.control = self.ship.control
        self.frame = guidance.frame
        self.relative_velocity = None
        self.signs = getattr(guidance,'rcs_signs',(1,1,1))
        self.next_health_check = 0.
        self.station_debris = self.debris()

    def debris(self):
        return {v._object_id for v in self.g.sc.vessels
                if v.name.startswith('ISS') and v.name != 'ISS'}

    def check_station(self,ut,distance):
        if ut < self.next_health_check or distance > 480:
            return
        self.next_health_check = ut+.6
        angular_velocity = self.g.iss.angular_velocity(self.frame)
        new_debris = self.debris()-self.station_debris
        if norm(angular_velocity) > .18 or new_debris:
            self.log('native_target_unstable',ut=ut,distance_m=distance,
                     angular_velocity_rad_s=angular_velocity,new_debris_ids=sorted(new_debris),
                     station_crew=sorted(k.name for k in self.g.iss.crew))
            raise UnstableStation('Native ISS angular rate or fragmentation exceeded the approach envelope')

    def retreat(self):
        self.control.throttle = 0
        t0,r,v,sr,sv = self.local_state()
        outward = unit(sub(r,sr))
        self.g.engage(self.ship.direction(self.frame))
        while True:
            t,r,v,sr,sv = self.local_state()
            relative = sub(v,sv)
            distance = norm(sub(r,sr))
            if distance > 440 and dot(relative,outward) > .9:
                self.log('native_safe_abort',ut=t,distance_m=distance,relative_m_s=norm(relative))
                return
            if t-t0 > 130:
                self.log('native_abort_latest_position',ut=t,distance_m=distance,relative_m_s=norm(relative))
                return
            self.accelerate(scale(sub(scale(outward,3.4),relative),.48))
            time.sleep(.16)

    def local_state(self):
        sc, g = self.g.sc, self.g
        ut = sc.ut
        r, v = self.ship.position(self.frame), self.ship.velocity(self.frame)
        sr = g.iss.orbit.position_at(ut, self.frame)
        sv = sub(g.iss.orbit.position_at(ut+.5,self.frame), g.iss.orbit.position_at(ut-.5,self.frame))
        return ut, r, v, sr, sv

    def accelerate(self, acceleration):
        x, y, z = self.g.sc.transform_direction(acceleration, self.frame, self.ship.reference_frame)
        control = self.control
        control.right = self.signs[0]*clip(x/self.accel[0], -.9, .9)
        control.forward = self.signs[1]*clip(y/self.accel[1], -.9, .9)
        control.up = self.signs[2]*clip(-z/self.accel[2], -.9, .9)

    def pulse_translation(self, acceleration, debt):
        x,y,z = self.g.sc.transform_direction(acceleration,self.frame,self.ship.reference_frame)
        for index,(field,component) in enumerate((('right',x),('forward',y),('up',-z))):
            command = self.signs[index]*clip(component/self.accel[index],-.9,.9)
            if abs(command) < .15:
                debt[index] += command
                if abs(debt[index]) < .15:
                    command = 0.
                else:
                    command = math.copysign(.15,debt[index])
                    debt[index] -= command
            else:
                debt[index] = 0.
            setattr(self.control,field,command)

    def stop(self):
        try:
            zero_translation(self.control)
            self.control.rcs = False
        except RuntimeError:
            # The former vessel may have disappeared into the native merge.
            pass

    def prepare_rcs(self):
        self.control.throttle = 0
        zero_translation(self.control)
        for actuator in self.ship.parts.rcs:
            actuator.pitch_enabled = False
            actuator.yaw_enabled = False
            actuator.roll_enabled = False
        self.control.rcs = True
        plus, minus = self.ship.available_rcs_force
        mass = self.ship.mass
        self.accel = tuple(max(.03, (abs(a)+abs(b))/(2*mass)) for a, b in zip(plus, minus))
        self.log('rcs_authority', ut=self.g.sc.ut, acceleration_m_s2=self.accel, positive_n=plus, negative_n=minus)

    def calibrate_translation(self, pointing):
        """Confirm control signs from small native thrust pulses clear of ISS."""
        t, r, _, sr, _ = self.local_state()
        if norm(sub(r,sr)) < 500:
            return
        self.g.align(pointing,4)
        controls = [('right',(1,0,0)),('forward',(0,1,0)),('up',(0,0,-1))]
        signs = []
        authority = list(self.accel)
        for index,(field,axis) in enumerate(controls):
            inertial_axis = self.g.sc.transform_direction(axis,self.ship.reference_frame,self.frame)
            t0 = self.g.sc.ut
            r0, v0 = self.ship.position(self.frame), self.ship.velocity(self.frame)
            setattr(self.control,field,.50)
            try:
                while self.g.sc.ut-t0 < 1.55:
                    time.sleep(.07)
            finally:
                setattr(self.control,field,0.)
            t1 = self.g.sc.ut
            r1,v1 = self.ship.position(self.frame),self.ship.velocity(self.frame)
            mid = scale(add(r0,r1),.5)
            g = scale(mid,-self.g.mu/norm(mid)**3)
            thrust_dv = sub(sub(v1,v0),scale(g,t1-t0))
            measured = dot(thrust_dv,inertial_axis)
            sign = -1 if measured < -.022 else 1
            signs.append(sign)
            measured_authority = abs(measured)/max(.5,t1-t0)/.5
            if .045 < measured_authority < 3:
                authority[index] = max(.045, measured_authority*.8+authority[index]*.2)
            self.log('rcs_axis_check',ut=t1,control=field,expected_axis_impulse_m_s=measured,
                     command_sign=sign,acceleration_m_s2=authority[index])
        self.signs = self.g.rcs_signs = tuple(signs)
        self.accel = tuple(authority)

    def match_station(self):
        # Keep engines outside loading range. A velocity-target burn closes any large final error.
        for attempt in range(3):
            now, r, v, sr, sv = self.local_state()
            offset, dv = sub(sr, r), sub(v, sv)
            if norm(offset) < 2350 and norm(dv) < 13:
                return
            travel = norm(offset)-1300
            if travel <= 0:
                self.g.impulse(scale(dv, -1), now+38, 'local_velocity_match')
                continue
            if norm(offset) > 130_000:
                raise RuntimeError('Rendezvous ended outside local acquisition range')
            target = unit(offset)
            desired = add(sv, scale(target, min(70, max(8, travel/130))))
            self.g.impulse(sub(desired, v), now+40, 'local_approach_start')
            while True:
                t, r, v, sr, sv = self.local_state()
                ds, dv = sub(sr,r), sub(v,sv)
                speed = norm(dv)
                closing = dot(dv, unit(ds))
                left = norm(ds)
                if left < 1600+max(0, closing)*56 or closing < 2 or t-now > 1500:
                    self.g.impulse(scale(dv, -1), t+24, 'local_approach_brake')
                    break
                if left > 6200 and closing > 8:
                    self.g.coast(t+min(80, max(12, (left-5300)/closing/3)))
                else:
                    time.sleep(.4)
        _, r, v, sr, sv = self.local_state()
        if norm(sub(r,sr)) > 2350 or norm(sub(v,sv)) > 13:
            raise RuntimeError('Could not secure slow close-range acquisition')

    def station_port(self):
        ports = self.g.iss.parts.docking_ports
        candidates = [p for p in ports if p.part.name == PORT and p.state.name == 'ready'
                      and not p.shielded]
        if not candidates:
            raise RuntimeError('Passive ISS has no native ready size1 docking port')
        if len(candidates) == 1:
            return candidates[0]
        r = self.ship.position(self.frame)
        return min(candidates, key=lambda p: norm(sub(p.position(self.frame), r)))

    def drive(self, port, own, waypoint, tolerance, limit, budget, label, final=False):
        last_log = -1e6
        started = self.g.sc.ut
        previous_error = None
        while True:
            if final and native_docked(own):
                return True
            try:
                ut = self.g.sc.ut
                own_pos = own.position(self.frame)
                target_pos = port.position(self.frame)
                outward = unit(port.direction(self.frame))
                center = self.g.iss.position(self.frame)
                self.check_station(ut,norm(sub(own_pos,center)))
            except UnstableStation:
                raise
            except RuntimeError:
                if final and native_docked(own):
                    return True
                raise
            self.g.attitude(scale(outward, -1))
            error = sub(waypoint(own_pos, target_pos, outward, center), own_pos)
            distance = norm(error)
            if previous_error:
                old_ut, old_error = previous_error
                dt = ut-old_ut
                if .03 < dt < 1.5:
                    sample = scale(sub(old_error, error), 1/dt)
                    self.relative_velocity = add(scale(self.relative_velocity, .73), scale(sample, .27)) if self.relative_velocity is not None else sample
            if self.relative_velocity is None:
                _, _, v, _, sv = self.local_state()
                self.relative_velocity = sub(v, sv)
            previous_error = ut, error
            speed = norm(self.relative_velocity)
            alignment = math.degrees(angle(self.ship.direction(self.frame), scale(outward, -1)))
            if not final and distance < tolerance and speed < max(.33, tolerance*.085) and alignment < 8:
                self.log('proximity_waypoint', name=label, ut=ut, error_m=distance, relative_m_s=speed)
                zero_translation(self.control)
                self.relative_velocity = None
                return False
            if ut-started > budget:
                raise RuntimeError(f'Proximity waypoint {label} timed out at {distance:.2f} m')
            gravity_diff = sub(scale(center, -self.g.mu/norm(center)**3), scale(own_pos, -self.g.mu/norm(own_pos)**3))
            max_v = min(limit, math.sqrt(.19*distance), max(.075, .12*distance))
            intended = scale(error, max_v/max(distance, .001))
            if label == 'contact':
                axial = dot(sub(own_pos, target_pos), outward)
                lateral = norm(reject(sub(own_pos,target_pos),outward))
                if alignment > 5 or lateral > .22:
                    intended = reject(intended, outward)
                    if axial < .75:
                        intended = add(intended, scale(outward, .08))
            accel = add(scale(sub(intended, self.relative_velocity), .55 if distance < 15 else .31), gravity_diff)
            try:
                self.accelerate(accel)
            except RuntimeError:
                if final and native_docked(own):
                    return True
                raise
            if ut-last_log > (5 if distance < 30 else 15):
                self.log('proximity', name=label, ut=ut, error_m=distance, relative_m_s=speed,
                         port_distance_m=norm(sub(target_pos, own_pos)), aligned_error_deg=alignment)
                last_log = ut
            time.sleep(.14)

    def port_approach(self, target, own):
        frame = target.reference_frame
        previous = own.position(frame)
        previous_ut = self.g.sc.ut
        velocity = ZERO
        rejected = 0
        pulse_debt = [0.,0.,0.]
        self.accel = tuple(max(.05, value*.58) for value in self.accel)
        x,y,z = previous
        radius = norm(previous)
        if y < -8 and radius < 45:
            raise RuntimeError('Rescue port is on the station side of the exclusion corridor')
        direct = -.17 < y < 83 and math.hypot(x,z) < max(1.6,.40*y)
        stages = []
        if not direct:
            clearance = 74.
            ray = unit(previous)
            forward = (0.,1.,0.)
            stages.append((scale(ray,clearance),4.5,5.0,170,False))
            gap = angle(ray,forward)
            if gap > .12:
                lateral = reject(forward,ray)
                if norm(lateral)<.001:
                    lateral = reject((0.,0.,1.),ray)
                tangent = unit(lateral)
                count = max(1,math.ceil(gap/.35))
                for index in range(1,count+1):
                    turn = gap*index/count
                    point = scale(add(scale(ray,math.cos(turn)),scale(tangent,math.sin(turn))),clearance)
                    stages.append((point,3.0,4.5,105,False))
        start_range = max(1.,y) if direct else 74.
        for distance,tol,speed,budget in [(55.,2.2,3.3,155),(17.,.80,1.7,135),(5.,.31,.75,110),
                                           (1.25,.11,.32,85),(-.11,.04,.16,120)]:
            if distance <= start_range+1.:
                stages.append(((0.,distance,0.),tol,speed,budget,True))
        for goal,tolerance,speed_limit,budget,is_axis in stages:
            axial_goal = goal[1]
            t0 = self.g.sc.ut
            last_report = t0-9
            pass_since = None
            while True:
                if native_docked(own):
                    return
                try:
                    p = own.position(frame)
                    ut = self.g.sc.ut
                    self.check_station(ut, norm(p))
                    outward = unit(target.direction(self.frame))
                    self.g.attitude(scale(outward,-1))
                    error_deg = math.degrees(angle(own.direction(self.frame),scale(outward,-1)))
                    raw = sub(p,previous)
                    dt = ut-previous_ut
                    if .04 <= dt <= 1.0 and norm(raw) <= .8+14*dt:
                        velocity = add(scale(velocity,.68),scale(raw,.32/dt))
                        previous,previous_ut = p,ut
                        rejected = 0
                    elif dt >= .04:
                        rejected += 1
                        zero_translation(self.control)
                        if rejected >= 4:
                            previous,previous_ut,velocity = p,ut,ZERO
                            rejected = 0
                        if ut-t0 > budget:
                            raise RuntimeError(f'Unstable native relative port telemetry at {axial_goal:.2f} m')
                        time.sleep(.13)
                        continue
                    x,y,z = p
                    lateral = math.hypot(x,z)
                    error = sub(goal,p)
                    speed = norm(velocity)
                    if is_axis and y < -.35 and lateral > .5:
                        raise RuntimeError('Native approach departed the external port corridor')
                    if (not is_axis or axial_goal >= 0) and norm(error) < tolerance and speed < max(.20,.19*tolerance) and error_deg < 6:
                        pass_since = ut if pass_since is None else pass_since
                        if ut-pass_since >= .5:
                            self.log('native_port_waypoint',ut=ut,axial_goal_m=axial_goal,
                                     port_xyz_m=p,relative_m_s=speed,axis_error_deg=error_deg)
                            zero_translation(self.control)
                            break
                    else:
                        pass_since = None
                    if ut-t0 > budget:
                        raise RuntimeError(f'Native port waypoint {axial_goal:.2f} m timed out at {p}')
                    if is_axis:
                        vy = clip(.21*error[1],-speed_limit,speed_limit)
                        if axial_goal <= 5 and (lateral > max(.155,min(.52,.12*y)) or error_deg > 4.5):
                            vy = max(0.,vy) if y>.8 else max(.075,vy)
                        if abs(error[1]) < .5:
                            vy = clip(vy,-.16,.20)
                        lat_limit = min(1.2,speed_limit)
                        target_velocity = (clip(.29*error[0],-lat_limit,lat_limit),vy,
                                           clip(.29*error[2],-lat_limit,lat_limit))
                    else:
                        length = norm(error)
                        wanted = min(speed_limit, .18*length, math.sqrt(.34*length))
                        target_velocity = scale(error,wanted/max(.01,length))
                    delta = scale(sub(target_velocity,velocity),.68)
                    omega = self.g.iss.angular_velocity(frame)
                    center = self.g.iss.position(frame)
                    rotation_accel = add(cross(omega,cross(omega,sub(p,center))),
                                         scale(cross(omega,velocity),2))
                    accel = self.g.sc.transform_direction(add(delta,rotation_accel),frame,self.frame)
                    if is_axis and axial_goal <= 5:
                        self.pulse_translation(accel,pulse_debt)
                    else:
                        self.accelerate(accel)
                    if ut-last_report > 7:
                        self.log('native_relative_port',ut=ut,axial_goal_m=axial_goal,port_xyz_m=p,
                                 relative_m_s=speed,axis_error_deg=error_deg)
                        last_report = ut
                except UnstableStation:
                    raise
                except RuntimeError:
                    if native_docked(own):
                        return
                    raise
                time.sleep(.13)

    def docking(self):
        self.match_station()
        own, = [p for p in self.ship.parts.docking_ports if p.part.name == PORT]
        now = self.g.sc.ut
        deadline = now+240
        target = None
        self.prepare_rcs()
        try:
            while target is None:
                try:
                    target = self.station_port()
                    outward = unit(target.direction(self.frame))
                    if norm(target.position(self.frame)) < self.g.radius:
                        raise RuntimeError('Station part geometry is still unloaded')
                except (RuntimeError, ZeroDivisionError):
                    target = None
                    ut, r, v, sr, sv = self.local_state()
                    if ut > deadline:
                        raise RuntimeError('Station port did not load inside proximity range')
                    self.g.engage(unit(sub(sr, r)))
                    goal_v = scale(unit(sub(sr, r)), 4)
                    self.accelerate(scale(sub(goal_v, sub(v, sv)), .3))
                    time.sleep(.25)
            self.log('open_docking_ports', ut=self.g.sc.ut, rescue_port=own.part._object_id,
                     station_port=target.part._object_id, station_port_name=target.part.name)
            self.g.engage(scale(outward, -1))
            self.calibrate_translation(scale(outward,-1))
            self.port_approach(target,own)
        except UnstableStation:
            self.retreat()
            raise
        finally:
            self.stop()
        merged = self.g.sc.active_vessel
        zero_translation(merged.control)
        merged.control.throttle = 0
        merged.control.rcs = False
        merged.auto_pilot.disengage()
        docking_part = own.docked_part
        if docking_part is None or docking_part._object_id != target.part._object_id:
            raise RuntimeError('Native merge did not report the selected station port')
        self.log('native_dock_lock', ut=self.g.sc.ut, state=own.state.name,
                 rescue_port=own.part._object_id, station_port=docking_part._object_id,
                 merged_id=merged._object_id, native_vessels=[(x._object_id,x.name) for x in self.g.sc.vessels])
        return merged, own, target

    def transfer_and_undock(self, merged, own, target):
        pod, = [p for p in merged.parts.all if p.name == POD]
        cabins = {p.name:p for p in merged.parts.all if p.name in set(CREW_SOURCES.values())}
        crew = {person.name:person for person in merged.crew}
        if set(crew) != CREW_SOURCES.keys() or len(cabins) != 2:
            raise RuntimeError('Unexpected docked crew or cabin inventory')
        partial = pod.available_seats < 3
        for name, source in CREW_SOURCES.items():
            if pod.available_seats == 0:
                break
            source_cabin = cabins[source]
            before = (source_cabin.available_seats,pod.available_seats)
            try:
                self.g.sc.transfer_crew(crew[name],pod)
            except RuntimeError:
                if not partial:
                    raise
            time.sleep(.22)
            after = (source_cabin.available_seats,pod.available_seats)
            if partial and after == before:
                log_attempt = 'native_resume_seats_unchanged'
                self.log(log_attempt,ut=self.g.sc.ut,person=name,pod_open=after[1])
                continue
            if after != (before[0]+1,before[1]-1):
                raise RuntimeError(f'Native seat counts did not confirm {name} transfer: {before} to {after}')
            self.log('native_crew_transfer', ut=self.g.sc.ut, person=name,
                     source_part=source, source_id=source_cabin._object_id,
                     destination_part=pod.name, destination_id=pod._object_id,
                     source_open_before=before[0], source_open_after=after[0],
                     destination_open_before=before[1], destination_open_after=after[1])
        if pod.available_seats:
            raise RuntimeError('Three occupied rescue seats were not verified')
        saved_pod = pod._object_id
        try:
            own.undock()
        except RuntimeError:
            pass
        time.sleep(.7)
        if native_docked(own):
            for reference in (own,target):
                module = next(m for m in reference.part.modules if m.name == 'ModuleDockingNode')
                event = next((key for key in module.events_by_id if key.lower()=='undock'),None)
                if event is not None:
                    module.trigger_event_by_id(event)
                    time.sleep(.55)
                    if not native_docked(own):
                        break
        rescue = None
        for _ in range(35):
            vessels = self.g.sc.vessels
            for v in vessels:
                if v.name.startswith('SELENE-Rescue-') and any(p._object_id==saved_pod for p in v.parts.all):
                    rescue = v
                    break
            station = next((v for v in vessels if v.name=='ISS'),None)
            if rescue is not None and station is not None and station._object_id != rescue._object_id:
                break
            time.sleep(.18)
        else:
            raise RuntimeError('Native rescue and station separation was not confirmed')
        roster = sorted(person.name for person in rescue.crew)
        remaining = sorted(person.name for person in station.crew)
        if set(roster) != CREW_SOURCES.keys() or set(remaining) & CREW_SOURCES.keys():
            raise RuntimeError('Separated native vessel rosters do not confirm all three transfers')
        self.g.sc.active_vessel = rescue
        self.log('native_iss_separation', ut=self.g.sc.ut, rescue_id=rescue._object_id,
                 station_id=station._object_id, rescue_crew=roster, station_crew=remaining)
        return rescue, station
