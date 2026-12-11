# SELENE ISS rescue -- answer v1

## Entry point

```
LOCAL_WORKSPACE
```

Run from the workspace root that contains `public/` and `sandbox.json`
(the harness supplies `SELENE_SANDBOX_CONFIG` and `SELENE_RUN_ID`).

## What it does

Single launch vehicle, uncrewed at liftoff (probe core HECS2), carrying a
three-seat Mk1-3 recovery capsule.

1. Stage `SELENEQ2.craft` into the practice save and place it on the LaunchPad.
2. Wait for the ISS orbital plane to pass the pad (with a downrange lead),
   ignite the Mainsail first stage and fly a gravity-turn ascent.
3. Insert into a ~195 km parking orbit, align the plane with ISS, phase,
   and transfer up to the ISS altitude (~215 km).
4. Close the relative distance with Clohessy-Wiltshire two-impulse targeting,
   then align the capsule's size1 `dockingPort2` with the open ISS port and
   dock natively.
5. Transfer Valentina Kerman, Bill Kerman and Bob Kerman into the Mk1-3 pod
   with `SpaceCenter.transfer_crew`, verifying each seat natively.
6. Undock, verify the station is intact and the three crew are aboard.
7. Deorbit, hold the heat shield into the flow, deploy drogues then mains,
   touch down and recover the vessel natively.

## Native dependencies

See `dependencies.json`. Only the issued kRPC 0.5.4 client and the approved
native low-level interfaces are used. `Vessel.auto_pilot` is used strictly as
basic native attitude hold; every guidance decision is computed in `entry.py`.

## Evidence

Every phase emits a JSON line to stdout (captured in `records/run-<ID>/worker.log`)
and to `evidence-<run id>.jsonl` in the run workspace.