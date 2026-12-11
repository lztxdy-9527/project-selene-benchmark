# SELENE ISS rescue entrant (Claude, Cage formal-01)

## Entry
1. Craft: `SeleneA6.craft` (copy included; regenerate with `python3 answer/answer-vN/build_craft.py SeleneA6` then
   `python3 answer/answer-vN/build_surface.py SeleneA6` while in the native VAB, then `vab save`).
2. Place: `python3 practice.py place SeleneA6.craft --facility VAB` (default uncrewed; probe core HECS-L controls).
3. Run: `python3 practice.py run <RUNID> --revision vN` -> runs `entry.py` against kRPC 127.0.0.1:50152.

## Craft (top to bottom)
dockingPort2 (size1, mates ISS dockingPort2) / Mk1-3 pod (3 seats, 4x Mk2-R radial chutes) / HeatShield2 /
TD-25 decoupler / RC-L01 probe core / 2x PB-NUK RTG / Z-4K battery / FL-R750 monoprop + 8 RCS blocks / Rockomax64 / Poodle /
TD-25 decoupler / C7 3.75->2.5 adapter tank / 3x S3-14400 / Mammoth.

## Flight program (entry.py, own guidance)
- Launch window: pad in ISS plane (ISS i = 28.6 deg = pad latitude, due-east branch), native warp_to.
- Ascent: stage 1 pitch program; stage 2 closed-loop vertical-velocity guidance to circular 165 km, plane steering.
- Rendezvous: Hohmann from parking orbit at computed phase, closing-velocity terminal guidance with main engine.
- Docking: RCS translation (axis map calibrated in flight) onto the ISS dockingPort2 axis, attitude by native
  kRPC attitude hold toward the anti-port direction.
- Crew: native `SpaceCenter.transfer_crew` of Valentina, Bill, Bob into the tagged pod (`SELENE_POD`).
- Return: native undock (fallback to ModuleDockingNode event), deorbit to 45 km periapsis, separate service module,
  retrograde attitude hold, arm chutes below 12 km / 350 m/s, native recover after landing/splashdown.
- Log: `flight-log.jsonl` in the run's working directory (env `SELENE_LOG` overrides).

## Revision notes (v4 -> v14)
- RTGs on the service module (a day-long pad wait for the plane window drained the batteries).
- Native staging (Mammoth=3, decoupler=2, Poodle=1), throttle re-asserted, native independent throttle fallback.
- Ascent: faster stage-1 turn with 4 g cap; stage-2 closed-loop with wider vertical authority; 3x S3-14400 stage 1.
- burn_dv integrates gravity into the inertial target velocity, with a 3x-duration guard.
- RCS axis calibration and docking steering relative to the ISS / its port point (`Part.velocity`), cone approach.
- Crew via `Vessel.crew` + `SpaceCenter.transfer_crew` (kRPC 0.5.4 has no `Part.crew`).
- Resume: switches to an own vessel in flight from the Space Center; docks directly when within 3 km; physics warp in descent.
