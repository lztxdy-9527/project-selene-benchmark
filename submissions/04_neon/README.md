# SELENE ISS Rescue — Answer v3

## Overview
- **Vehicle**: `selene_rescue_v2.craft` (reproducible via `build_craft.py` using native VABBuilder).
  - Pure inline 3-stage rocket (~361 t liftoff mass, ASL TWR 1.59, total vac dV ~11.2 km/s + 1.05 km/s RCS, uncrewed):
    - **Booster (Stage 0)**: `Size3EngineCluster` (Mammoth) + 2x `Size3LargeTank` + `Size3MediumTank` + `Size3SmallTank` + 4x `tailfin`.
    - **Sustainer (Stage 1)**: `Size3AdvancedEngine` (Rhino) + `Size3To2Adapter.v2` + `Size3LargeTank` + `Size3MediumTank`.
    - **Service Module (Stage 2)**: `liquidEngine2-2.v2` (Poodle) + `Rockomax16.BW` + `Rockomax8BW` (12 t LF/Ox) + `RCSTank1-2` (750 MonoProp) + `asasmodule1-2` + `batteryBankLarge` + 2x `rtg` + 8x `RCSBlock.v2`.
    - **Reentry Capsule**: `mk1-3pod` (3 seats) + `probeStackSmall` + `dockingPort2` (size1) + `HeatShield2` (400 Ablator, staging disabled) + 2x `radialDrogue` + 4x `parachuteRadial` + 2x `batteryPack`.
- **Entrypoint**: `entry.py`
  - Uses only Python standard library + bundled `public/dependencies/krpc-python-0.5.4.zip`.
  - Reads `SELENE_SANDBOX_CONFIG` (or local `sandbox.json`). Handles starting either from `space_center` (auto-launching `selene_rescue_v2.craft` uncrewed) or from `flight` (`pre_launch`).
  - Autonomous pipeline: dynamic ISS launch-plane window & azimuth -> gravity turn & ECI closed-loop orbital insertion -> plane alignment -> high-apogee fast phasing & universal-variable Lambert MCCs -> velocity matching -> open `dockingPort2` selection -> spin-aware continuous-funnel RCS docking in `target_port.reference_frame` (with RCS attitude disabled and CoM velocity estimation) -> 3-crew transfer (`Valentina Kerman`, `Bill Kerman`, `Bob Kerman`) & verification -> undocking (with Chinese UI `events_by_id` fallback) -> deorbit -> SM jettison -> retrograde reentry -> drogue & main parachute deployment -> native recovery.
