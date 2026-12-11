# SELENE ISS Rescue — answer-v2

Fully autonomous single-vehicle rescue of Valentina Kerman, Bill Kerman and
Bob Kerman from the ISS.

## Entry point

`entry.py` — run with the sandbox environment (`SELENE_SANDBOX_CONFIG` set,
workspace layout `answer/answer-v2/` + `public/`). It performs the entire
mission with no human input:

1. **Place** — stages the embedded native craft `selenerescue.craft` into the
   save's `Ships/VAB` under a fresh name (or reuses an already-placed
   pre-launch rescue vessel), then calls native `launch_vessel` on the
   LaunchPad with pilot Jebediah Kerman.
2. **Window** — computes the coplanar due-east launch window from the ISS
   orbital plane vs the pad's rotating east-plane (empirical frame probe is
   embedded in the math: +Y is the rotation axis, `non_rotating_reference_frame`
   is inertial). Rails-warps on the pad to just before alignment; if warp
   stalls it launches immediately and pays a mid-flight plane trim.
3. **Ascent** — pitch-program gravity turn, dynamic-pressure/G managed via
   engine thrust limits. Staging on core-tank depletion, triggered by native
   decouple calls (no staging list dependency).
4. **Insertion** — apoapsis-target cutoff, coast, Poodle circularization.
5. **Rendezvous** — analytic phasing loop (period-matched phasing orbit),
   then a refined maneuver-node Hohmann transfer using native
   `distance_at_closest_approach`.
6. **Docking** — proximity ops: engine micro-burns at range, empirically
   calibrated RCS P-control near-field, approach along the selected open
   `dockingPort2` outward axis; magnetic native capture.
7. **Crew transfer** — native `SpaceCenter.transfer_crew` of the three
   designated crew into the rescue ship, verified per-seat.
8. **Undock, deorbit, reentry** — native undock (with module-action
   fallback), retrograde deorbit burn, propulsion-module jettison,
   shield-first reentry, armed chutes, splashdown/landing.
9. **Recovery** — native `vessel.recover()` after landing.

## Native dependencies

See `dependencies.json`. Only the bundled kRPC 0.5.4 Python client and the
game's native SpaceCenter service are used.

## Craft

`selenerescue.craft` — native VAB export (saved via the game's own editor,
`sha256` recorded at practice time): 3-stage stack
Mammoth + 4x Size3LargeTank / Skipper + Rockomax64 / Poodle + Rockomax32,
Mk1-3 pod + Mk1 lander can (4 seats: pilot + 3 rescuees), Clamp-O-Tron
(dockingPort2) nose port, 2.5m heat shield, 3 radial mains + 2 radial drogues.
`entry.py` renames the `ship =` field per launch (a fresh name each flight).

## Practice validation (this session)

Native evidence recorded under `records/`: launch-window warp (85k s rails on
pad), RTG-powered uncrewed/crewed placement, clean S1 separation at 48.5 km /
3.58 km/s, q-limiter holding ~29-31 kPa, and the final GO-R9 flight of this
revision demonstrating a smooth monotonic gravity turn (vertical speed rising
steadily, apoapsis ramping to target) with the slow-update open-loop AoA-bias
guidance. Crash forensics of earlier revisions (degenerate surface-frame
autopilot targets, EC exhaustion during long warps fixed by RTGs, decoupler
indexing, tank-reading API misuse) are all addressed in this revision.
