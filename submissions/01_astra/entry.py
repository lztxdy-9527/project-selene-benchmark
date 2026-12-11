from pathlib import Path
import sys, os, json, time, math
here=Path(__file__).resolve().parent
base=next(p for p in [Path.cwd(),*Path.cwd().parents,here,*here.parents] if (p/'sandbox.json').is_file() and (p/'public').is_dir())
sys.path.insert(0,str(base/'public/dependencies/krpc-python-0.5.4.zip')+'/krpc-0.5.4')
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION','python')
import krpc
port=json.loads((base/'sandbox.json').read_text(encoding='utf-8-sig'))['port']
c=krpc.connect(name='Selene flight',address='127.0.0.1',rpc_port=port,stream_port=port+1)
sc=c.space_center
NAMES={'Valentina Kerman','Bill Kerman','Bob Kerman'}

def report_roster():
    records=[]
    for name in sorted(NAMES):
        kerbal=sc.get_kerbal(name)
        records.append((name,kerbal.roster_status.name if kerbal else 'missing',kerbal.on_mission if kerbal else None))
    print('NATIVE ROSTER',records,flush=True)
    manifest={ship.name:[person.name for person in ship.crew] for ship in sc.vessels}
    print('NATIVE VESSEL MANIFESTS',manifest,flush=True)
    return all(status=='available' for _,status,_ in records) and all(NAMES.isdisjoint(crew) for crew in manifest.values())

if c.krpc.current_game_scene.name=='space_center':
    # This mode can also be used to read the roster again after native recovery.
    if not report_roster():
        raise SystemExit('Flight requires the rescue craft placed on the launch pad.')
    raise SystemExit(0)
v=sc.active_vessel
joined=(v.name=='ISS' and any(p.name=='mk1-3pod' for p in v.parts.all) and any(p.name=='probeStackSmall' for p in v.parts.all))
assert v.name.startswith('SeleneA') or joined, v.name
iss=next(s for s in sc.vessels if s.name=='ISS')
b=v.orbit.body; frame=b.non_rotating_reference_frame
def log(*args): print(*args,flush=True)
log('SHIP',v.name,'mass',v.mass,'control',v.control.source,'lat',v.flight().latitude,'target',iss.orbit.apoapsis_altitude,iss.orbit.periapsis_altitude,iss.orbit.inclination)
for e in v.parts.engines: log('ENGINE',e.part.name,e.max_thrust,e.vacuum_specific_impulse)
for p in v.parts.all:
    if p.resources.has_resource('LiquidFuel'): log('TANK',p.name,p.mass,p.dry_mass)
log('END OF PAD INSPECTION')
def dot(a,b): return sum(i*j for i,j in zip(a,b))
def mul(a,k): return tuple(x*k for x in a)
def add(a,b): return tuple(i+j for i,j in zip(a,b))
def sub(a,b): return add(a,mul(b,-1))
def norm(a): return math.sqrt(dot(a,a))
def unit(a): return mul(a,1/max(norm(a),1e-12))
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def coast(ut):
    if ut-sc.ut>8:
        log('WARP',round(ut-sc.ut)); sc.warp_to(ut)
def window():
    now=sc.ut; o=iss.orbit
    a=unit(o.position_at(now,frame)); q=unit(o.position_at(now+o.period/4,frame)); q=unit(sub(q,mul(a,dot(q,a))))
    f=v.flight(); lat=f.latitude; lon=f.longitude
    p0=b.position_at_altitude(lat,lon,0,frame); p90=b.position_at_altitude(lat,lon+90,0,frame); p180=b.position_at_altitude(lat,lon+180,0,frame)
    center=mul(add(p0,p180),.5); x=sub(p0,center); y=sub(p90,center)
    def score(t):
        rot=t*2*math.pi/period
        # ISS should pass the inertial launch position shortly after liftoff.
        angle=(t+110)*2*math.pi/orb
        site=unit(add(center,add(mul(x,math.cos(rot)),mul(y,math.sin(rot)))))
        return norm(sub(site,add(mul(a,math.cos(angle)),mul(q,math.sin(angle)))))
    period=b.rotational_period; orb=o.period
    t=min(range(10,180000,5), key=score); log('WINDOW',t,score(t)); coast(now+t)
ap=v.auto_pilot
def orient(pitch,heading=90):
    ap.reference_frame=v.surface_reference_frame; ap.target_pitch_and_heading(pitch,heading); ap.target_roll=float('nan'); ap.engage()
def stage(name):
    global v,ap
    e=next(e for e in v.parts.engines if e.part.name==name)
    if not e.active: e.active=True
    return e
def powered():
    global v,ap
    engine_order=['Size3EngineCluster','liquidEngineMainsail.v2','liquidEngine2-2.v2']
    eng=next(e for n in engine_order for e in v.parts.engines if e.part.name==n)
    if not eng.active: eng.active=True
    if eng.has_fuel: return
    next_id=engine_order.index(eng.part.name)+1
    if next_id>=len(engine_order): raise RuntimeError('Upper stage exhausted')
    p=eng.part
    while p.decoupler is None: p=p.parent
    p.decoupler.decouple(); time.sleep(.2); v=sc.active_vessel; ap=v.auto_pilot; stage(engine_order[next_id]); log('STAGED',v.mass)
def ascent():
    if v.situation.name=='pre_launch':
        log('PAD',v.control.state,v.resources.amount('ElectricCharge'),v.control.current_stage,v.flight().pitch,v.control.throttle,[(e.active,e.has_fuel,e.thrust) for e in v.parts.engines])
        if not any(e.active for e in v.parts.engines): window()
        v.control.throttle=.72
        if v.control.current_stage>max(e.part.stage for e in v.parts.engines): v.control.activate_next_stage()
    orient(90); v.control.throttle=.68; powered(); start=sc.ut; prev=-100
    while v.orbit.apoapsis_altitude<205000:
        f=v.flight(b.reference_frame); alt=f.mean_altitude; sp=f.speed; vs=f.vertical_speed
        # Limit the early turn to keep the stack inside its aerodynamic envelope.
        pitch=max(1,90-max(0,sp-75)*.066) if sp<650 else max(1,52-(sp-650)*.021)
        if alt>50000: pitch=max(2,min(40,12+(850-vs)*.035))
        orient(pitch); v.control.throttle=min(1, max(.35,(2.05 if alt<50000 else 3.4)*9.81*v.mass/max(1,v.available_thrust)))
        powered()
        if sc.ut-prev>10: log('ASCENT',round(sc.ut-start),round(alt),round(sp),round(vs),round(v.orbit.apoapsis_altitude),round(pitch),round(v.flight().pitch),round(v.thrust)); prev=sc.ut
        if sc.ut-start>650 or (vs < -80 and alt<50000): raise RuntimeError('Ascent trajectory lost')
        time.sleep(.16)
    v.control.throttle=0
def circularize():
    o=v.orbit; mu=b.gravitational_parameter; goal=o.apoapsis; speed=math.sqrt(mu*(2/goal-1/o.semi_major_axis)); dv=math.sqrt(mu/goal)-speed
    t=dv*v.mass/max(1,v.available_thrust); log('INSERTION',dv,t,o.time_to_apoapsis)
    coast(sc.ut+o.time_to_apoapsis-t*.55-10)
    orient(0)
    while o.time_to_apoapsis>max(t*.55,2) and o.time_to_apoapsis<1500: time.sleep(.2)
    while v.orbit.periapsis_altitude<180000:
        f=v.flight(b.reference_frame); vs=f.vertical_speed
        pitch=max(-15,min(28,-vs*.15+(202000-f.mean_altitude)*.00035))
        orient(pitch); v.control.throttle=1; powered(); time.sleep(.16)
    v.control.throttle=0; log('ORBIT',v.orbit.apoapsis_altitude,v.orbit.periapsis_altitude,v.orbit.relative_inclination(iss.orbit))
if v.orbit.periapsis_altitude<140000:
    if v.orbit.apoapsis_altitude<200000: ascent()
    circularize()
# Two-body transfer planner. Vector operations use the inertial frame throughout.
def orbit_model(o,ut):
    mu=b.gravitational_parameter
    r=o.position_at(ut,frame); h=.5
    vel=mul(sub(o.position_at(ut+h,frame),o.position_at(ut-h,frame)),1/(2*h))
    radius=norm(r); speed=norm(vel); a=1/(2/radius-speed**2/mu)
    n=math.sqrt(mu/a**3); ev=mul(sub(mul(r,speed**2-mu/radius),mul(vel,dot(r,vel))),1/mu)
    ecc=norm(ev); x=unit(ev) if ecc>1e-8 else unit(r); y=unit(cross(cross(r,vel),x)); fac=math.sqrt(1-ecc**2)
    E=math.atan2(dot(r,y)/(a*fac),dot(r,x)/a+ecc); M=E-ecc*math.sin(E)
    def state(t):
        m=(M+n*(t-ut))%(2*math.pi); e=m
        for _ in range(5): e-=(e-ecc*math.sin(e)-m)/(1-ecc*math.cos(e))
        co,si=math.cos(e),math.sin(e)
        return mul(add(mul(x,co-ecc),mul(y,fac*si)),a),mul(add(mul(x,-si),mul(y,fac*co)),a*n/(1-ecc*co))
    return state

def lambert(r,s,dt,mu):
    a,bm=norm(r),norm(s); cos=max(-1,min(1,dot(r,s)/(a*bm)))
    A=math.sqrt(a*bm*(1+cos))
    if A<1: return None
    lo,hi=-4,39.46
    for _ in range(41):
        z=(lo+hi)/2; k=math.sqrt(abs(z))
        if k<.0001: C,S=.5,1/6
        elif z>0: C,S=(1-math.cos(k))/z,(k-math.sin(k))/k**3
        else: C,S=(math.cosh(k)-1)/(-z),(math.sinh(k)-k)/k**3
        y=a+bm+A*(z*S-1)/math.sqrt(C)
        if y<=0: lo=z; continue
        duration=((y/C)**1.5*S+A*math.sqrt(y))/math.sqrt(mu)
        if duration<dt: lo=z
        else: hi=z
    if y<=0 or abs(duration-dt)>.3: return None
    g=A*math.sqrt(y/mu)
    return mul(sub(s,mul(r,1-y/a)),1/g),mul(sub(mul(s,1-y/bm),r),1/g)

def aim(vec):
    ap.reference_frame=frame; ap.target_direction=unit(vec); ap.target_roll=float('nan'); ap.engage()
def execute_velocity(correction,tol=.4,timeout=180):
    start=sc.ut
    try:
        while sc.ut-start<timeout:
            residual=correction(); speed=norm(residual)
            if speed<tol: return
            aim(residual); pointing=dot(unit(v.direction(frame)),unit(residual))
            acc=v.available_thrust/max(v.mass,1)
            v.control.throttle=min(1,speed/max(acc*.75,.01)) if pointing>.998 else 0
            if not any(e.active and e.has_fuel for e in v.parts.engines): powered()
            time.sleep(.13)
        raise RuntimeError('Velocity correction timed out')
    finally: v.control.throttle=0
def rendezvous():
    now=sc.ut; us=orbit_model(v.orbit,now); them=orbit_model(iss.orbit,now); mu=b.gravitational_parameter; best=None
        # Report native and fitted states before a transfer is selected.
    log('GEOMETRY',v.orbit.period,iss.orbit.period, norm(sub(us(now)[0],them(now)[0])),norm(sub(us(now)[1],v.velocity(frame))),norm(sub(them(now+600)[0],iss.orbit.position_at(now+600,frame))))
    for wait in range(60,360000,240):
        r,vel=us(now+wait)
        for duration in (500,800,1100,1450,1750,2050,2350):
            s,sv=them(now+wait+duration); sol=lambert(r,s,duration,mu)
            if not sol: continue
            vv,end=sol
            h=norm(cross(r,vv)); ecc=math.sqrt(max(0,1+(dot(vv,vv)-2*mu/norm(r))*h*h/mu**2))
            peri=h*h/(mu*(1+ecc))-b_radius
            cost=norm(sub(vv,vel))+norm(sub(sv,end))+wait*.001
            if peri>150000 and (best is None or cost<best[0]): best=cost,wait,duration,vv,vel
    if best is None: raise RuntimeError('No safe transfer trajectory found')
    cost,wait,dt,vv,vel=best; dep=now+wait; arrival=dep+dt
    log('TRANSFER',cost,wait,dt,'deltaV',norm(sub(vv,vel))); coast(dep-30); aim(sub(vv,vel))
    while sc.ut<dep-min(22,norm(sub(vv,vel))*v.mass/max(v.available_thrust,1)*.45): time.sleep(.15)
    def correction():
        t=sc.ut; dest=iss.orbit.position_at(arrival,frame); dest=add(dest,mul(unit(dest),180))
        solution=lambert(v.position(frame),dest,arrival-t,mu)
        if solution is None: raise RuntimeError('Transfer became infeasible')
        return sub(solution[0],v.velocity(frame))
    execute_velocity(correction)
    for before in (300,90):
        if arrival-sc.ut>before+30:
            coast(arrival-before); execute_velocity(correction,tol=.3)
    coast(arrival-35)
    log('INTERCEPT',range_to_iss())

def range_to_iss():
    t=sc.ut
    return norm(sub(v.orbit.position_at(t,frame),iss.orbit.position_at(t,frame)))

def final_approach():
    # Both conics are sampled at one epoch, including while the ISS is packed.
    start=sc.ut; previous=-1e10
    while sc.ut-start<1200:
        t=sc.ut
        r=iss.orbit.position_at(t,frame); our=v.orbit.position_at(t,frame)
        off=sub(add(r,mul(unit(r),160)),our)
        relv=sub(sub(v.orbit.position_at(t+.5,frame),v.orbit.position_at(t-.5,frame)),
                 sub(iss.orbit.position_at(t+.5,frame),iss.orbit.position_at(t-.5,frame)))
        d=norm(off); speed=min(155, .025*d, math.sqrt(2.0*d))
        if d<26 and norm(relv)<1.5:
            v.control.throttle=0; log('PROXIMITY',range_to_iss(),norm(relv)); return
        delta=sub(mul(unit(off),speed),relv)
        if t-previous>8:
            log('CLOSING',round(d),round(norm(relv),2),round(norm(delta),2),round(v.resources.amount('LiquidFuel'),2)); previous=t
        if norm(delta)>.4:
            aim(delta); pointing=dot(unit(v.direction(frame)),unit(delta))
            v.control.throttle=min(1,norm(delta)*v.mass/max(1,v.available_thrust)*.9) if pointing>.995 else 0
        else: v.control.throttle=0
        time.sleep(.15)
    v.control.throttle=0; raise RuntimeError('Close approach timed out')

b_radius=b.equatorial_radius
if not joined and range_to_iss()>60000: rendezvous()
if not joined and (range_to_iss()>220 or norm(v.velocity(iss.orbital_reference_frame))>2.5): final_approach()
def dock():
    own=next(p for p in v.parts.docking_ports if p.part.name=='dockingPort2')
    target=next(p for p in iss.parts.docking_ports if p.part.name=='dockingPort2' and p.state.name=='ready')
    capsule=next(p for p in v.parts.all if p.name=='mk1-3pod')
    v.parts.controlling=own.part; sc.target_docking_port=target
    ctrl=v.control; ctrl.throttle=0; ctrl.rcs=True
    for r in v.parts.rcs:
        r.pitch_enabled=False; r.yaw_enabled=False; r.roll_enabled=False
    tf=target.reference_frame; vf=v.reference_frame
    aim(mul(target.direction(frame),-1))
    initial=own.position(tf); x,y,z=initial
    side=unit((x,0,z)) if math.hypot(x,z)>1 else (1,0,0)
    waypoints=[]
    if y<30 and (math.hypot(x,z)>9 or y<0):
        waypoints.extend([add(mul(side,85),(0,y,0)),add(mul(side,85),(0,70,0))])
    if waypoints or math.hypot(x,z)>9 or y>67: waypoints.append((0,65,0))
    if waypoints or y>14: waypoints.append((0,12,0))
    if waypoints or y>4: waypoints.append((0,3,0))
    waypoints.append((0,-.6,0))
    prev_pos=own.position(tf); prev_t=sc.ut; filtered=own.part.velocity(tf)
    last=-1e10
    for goal in waypoints:
        state=own.state.name; start=sc.ut
        while state not in ('docked','docking'):
            aim(mul(target.direction(frame),-1)); pos=own.position(tf); error=sub(goal,pos); dist=norm(error)
            if dist<(2 if goal[1]>=60 else .55) and goal[1]>0: break
            vmax=6 if goal[1]>=60 else (1.2 if goal[1]>5 else .22)
            speed=min(vmax, dist*.16,math.sqrt(.13*dist))
            desired=mul(unit(error),speed)
            now=sc.ut
            if now-prev_t>.24:
                measured=mul(sub(pos,prev_pos),1/(now-prev_t))
                filtered=add(mul(filtered,.48),mul(measured,.52)); prev_t=now; prev_pos=pos
            vel=filtered
            acc=sc.transform_direction(mul(sub(desired,vel),.85),tf,vf)
            # Each opposing pair of RV-105s supplies roughly 2 kN per axis.
            cmd=[max(-1,min(1,a*v.mass/2200)) for a in acc]
            ctrl.right,ctrl.forward,ctrl.up=cmd[0],cmd[1],-cmd[2]
            if sc.ut-last>6:
                log('DOCK',goal,tuple(round(i,2) for i in pos),tuple(round(i,2) for i in vel),state); last=sc.ut
            if sc.ut-start>600: raise RuntimeError('Docking waypoint timeout')
            time.sleep(.12); state=own.state.name
        if state in ('docking','docked'): break
    ctrl.forward=ctrl.up=ctrl.right=0
    for _ in range(100):
        if own.state.name=='docked': break
        time.sleep(.2)
    if own.state.name!='docked': raise RuntimeError('Did not acquire docking lock')
    log('LOCK',own.state.name,own.docked_part.name); return own,capsule

def transfer_and_depart(port,capsule):
    global v,ap
    merged=capsule.vessel
    log('MERGED',merged.name,[(p.name,p.available_seats) for p in merged.parts.all if p.name in ('mk1-3pod','cupola','mk2LanderCabin','mk2LanderCabin.v2')])
    names={c.name for c in merged.crew}; assert NAMES<=names
    order=['Valentina Kerman','Bill Kerman','Bob Kerman']
    # A resumption follows the same fixed transfer sequence and seat count.
    for name in order[3-capsule.available_seats:]:
        for attempt in range(6):
            crew=next(person for person in capsule.vessel.crew if person.name==name)
            before=capsule.available_seats
            srcname='cupola' if name=='Bob Kerman' else 'mk2LanderCabin.v2'
            source=next(p for p in capsule.vessel.parts.all if p.name==srcname)
            vacant=source.available_seats
            log('CABIN BEFORE',name,srcname,vacant,capsule.name,before)
            try: sc.transfer_crew(crew,capsule)
            except Exception as err: log('TRANSFER RESPONSE',str(err).splitlines()[0])
            time.sleep(1)
            after=capsule.available_seats
            log('CABIN AFTER',name,srcname,source.available_seats,capsule.name,after)
            if after==before-1 and source.available_seats==vacant+1: break
            time.sleep(1)
        else: raise RuntimeError('Transfer unconfirmed: '+name)
    assert capsule.available_seats==0
    try: port.undock()
    except Exception as exc: log('UNDOCK RESPONSE',exc)
    time.sleep(1)
    if port.state.name=='docked':
        for m in port.part.modules:
            if 'Undock' in m.events_by_id: m.trigger_event_by_id('Undock'); break
    time.sleep(1); v=capsule.vessel
    assert port.state.name!='docked' and {c.name for c in v.crew}==NAMES
    assert all(p.name!='cupola' for p in v.parts.all)
    sc.active_vessel=v; ap=v.auto_pilot; log('SEPARATED',v.name,[c.name for c in v.crew])
    v.control.rcs=True; v.control.forward=-1; time.sleep(4); v.control.forward=0; time.sleep(6)
def return_home():
    global v,ap
    vel=v.velocity(frame); aim(mul(vel,-1))
    while dot(unit(v.direction(frame)),unit(v.velocity(frame)))>-.995: time.sleep(.2)
    while v.orbit.periapsis_altitude>51000:
        aim(mul(v.velocity(frame),-1)); powered(); v.control.throttle=min(.7,max(.05,(v.orbit.periapsis_altitude-50000)/18000)); time.sleep(.12)
    v.control.throttle=0
    log('ENTRY ORBIT',v.orbit.periapsis_altitude,[c.name for c in v.crew])
    cap=next(p for p in v.parts.all if p.name=='mk1-3pod')
    dec=next(d for d in v.parts.decouplers if d.part.parent and d.part.parent.name=='HeatShield2')
    dec.decouple(); time.sleep(.5); v=cap.vessel; sc.active_vessel=v; ap=v.auto_pilot; v.control.rcs=False
    while v.flight().mean_altitude>145000:
        remaining=v.orbit.time_to_periapsis
        if remaining<120: break
        coast(sc.ut+min(90,remaining-70))
    last=0
    while v.situation.name not in ('landed','splashed'):
        f=v.flight(b.reference_frame); alt=f.mean_altitude; speed=f.speed
        if speed>90:
            aim(mul(sc.transform_direction(v.velocity(b.reference_frame),b.reference_frame,frame),-1))
        if speed<245 and alt<8500:
            for chute in v.parts.parachutes:
                if not chute.deployed: chute.deploy()
        if sc.ut-last>12: log('DESCENT',round(alt),round(speed),[p.state.name for p in v.parts.parachutes]); last=sc.ut
        time.sleep(.28)
    for _ in range(30):
        if v.recoverable: break
        time.sleep(.4)
    assert v.recoverable and {c.name for c in v.crew}==NAMES
    log('RECOVERY',v.situation.name,v.name,[(c.name,c.roster_status.name) for c in v.crew])
    v.recover(); log('RECOVERY REQUEST COMPLETE')
    for attempt in range(25):
        time.sleep(1)
        try:
            if c.krpc.current_game_scene.name=='space_center' and report_roster(): return
        except Exception as err: log('ROSTER READBACK',str(err).splitlines()[0])
    log('Native recovery returned. Roster readback pending.')
if joined:
    cap=next(p for p in v.parts.all if p.name=='mk1-3pod')
    own_port=next(d for d in v.parts.docking_ports if d.part.name=='dockingPort2' and ('probeStackSmall' in [p.name for p in d.part.children] or (d.part.parent and d.part.parent.name=='probeStackSmall')))
else: own_port,cap=dock()
transfer_and_depart(own_port,cap)
return_home()
