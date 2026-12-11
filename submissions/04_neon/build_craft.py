"""Reproducible native VABBuilder script for selene_rescue_v2."""
import json
import math
from pathlib import Path
import sys


def build(craft_name="selene_rescue_v2", port=50000):
    z = Path(__file__).resolve().parents[2] / "public/dependencies/krpc-python-0.5.4.zip"
    sys.path.insert(0, str(z) + "/krpc-0.5.4")
    import krpc

    conn = krpc.connect(name="build_craft_v2", address="127.0.0.1", rpc_port=port, stream_port=None)
    try:
        vb = conn.vab_builder

        def jcall(fn, *args):
            r = json.loads(fn(*args))
            if isinstance(r, dict) and r.get("error"):
                raise RuntimeError(f"VAB error: {r}")
            return r

        def get_id(r):
            for k in ("craft_id", "part_id", "id"):
                if k in r:
                    return r[k]
            raise RuntimeError(f"No id in {r}")

        def stack(parent_id, parent_node, child_part, child_node):
            return get_id(jcall(vb.attach_stack, parent_id, parent_node, child_part, child_node))

        def surf(parent_id, child_part, x, y, z, nx, ny, nz, roll=0.0):
            return get_id(jcall(vb.attach_surface, parent_id, child_part,
                                float(x), float(y), float(z), float(nx), float(ny), float(nz), float(roll)))

        # Capsule: mk1-3pod + probeStackSmall + dockingPort2 + chutes + batteries + HeatShield2
        res = jcall(vb.new_craft, craft_name, "mk1-3pod")
        pod_id = get_id(res)
        probe_id = stack(pod_id, "top", "probeStackSmall", "bottom")
        stack(probe_id, "top", "dockingPort2", "bottom")

        main_chutes = []
        for deg in (45, 135, 225, 315):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            main_chutes.append(surf(pod_id, "parachuteRadial", 0.87 * c, 0.50, 0.87 * s, 0.937 * c, 0.350, 0.937 * s))

        drogue_chutes = []
        for deg in (0, 180):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            drogue_chutes.append(surf(pod_id, "radialDrogue", 0.76 * c, 0.80, 0.76 * s, 0.937 * c, 0.350, 0.937 * s))

        for deg in (90, 270):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            surf(pod_id, "batteryPack", 0.76 * c, 0.80, 0.76 * s, 0.937 * c, 0.350, 0.937 * s)

        hs_id = stack(pod_id, "bottom", "HeatShield2", "top")

        # Stage 2: High-Margin Service Module (750 MonoProp + 12t LF/Ox + Poodle)
        dec_sm_id = stack(hs_id, "bottom", "Decoupler.2", "top")
        rw_id = stack(dec_sm_id, "bottom", "asasmodule1-2", "top")
        bat_id = stack(rw_id, "bottom", "batteryBankLarge", "top")
        rcs_tank_id = stack(bat_id, "bottom", "RCSTank1-2", "top")
        sm_tank1_id = stack(rcs_tank_id, "bottom", "Rockomax16.BW", "top")
        sm_tank2_id = stack(sm_tank1_id, "bottom", "Rockomax8BW", "top")

        # 2x RTGs on RCSTank1-2 (radius 1.25m)
        for deg in (45, 225):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            surf(rcs_tank_id, "rtg", 1.25 * c, 0.0, 1.25 * s, c, 0.0, s)

        # Balanced 8x RCSBlock.v2 (4 on RCSTank1-2 upper + 4 on Rockomax16.BW lower)
        for deg in (0, 90, 180, 270):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            surf(rcs_tank_id, "RCSBlock.v2", 1.25 * c, 0.25, 1.25 * s, c, 0.0, s)
            surf(sm_tank1_id, "RCSBlock.v2", 1.25 * c, -0.60, 1.25 * s, c, 0.0, s)

        poodle_id = stack(sm_tank2_id, "bottom", "liquidEngine2-2.v2", "top")

        # Stage 1: Size 3 Sustainer (123t LF/Ox + Rhino)
        dec_s1_id = stack(poodle_id, "bottom", "Decoupler.2", "top")
        adp_id = stack(dec_s1_id, "bottom", "Size3To2Adapter.v2", "top")
        s1_t1 = stack(adp_id, "bottom", "Size3LargeTank", "top")
        s1_t2 = stack(s1_t1, "bottom", "Size3MediumTank", "top")
        rhino_id = stack(s1_t2, "bottom", "Size3AdvancedEngine", "top")

        # Stage 0: Size 3 Booster (198t LF/Ox + Mammoth + 4 tailfins)
        dec_s0_id = stack(rhino_id, "bottom", "Decoupler.3", "top")
        s0_t1 = stack(dec_s0_id, "bottom", "Size3LargeTank", "top")
        s0_t2 = stack(s0_t1, "bottom", "Size3LargeTank", "top")
        s0_t3 = stack(s0_t2, "bottom", "Size3MediumTank", "top")
        s0_t4 = stack(s0_t3, "bottom", "Size3SmallTank", "top")

        for deg in (0, 90, 180, 270):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            surf(s0_t4, "tailfin", 1.875 * c, -0.25, 1.875 * s, c, 0.0, s)

        mammoth_id = stack(s0_t4, "bottom", "Size3EngineCluster", "top")

        vb.set_stage(mammoth_id, 7, 7)
        vb.set_stage(dec_s0_id, 6, 6)
        vb.set_stage(rhino_id, 5, 5)
        vb.set_stage(dec_s1_id, 4, 4)
        vb.set_stage(poodle_id, 3, 3)
        vb.set_stage(dec_sm_id, 2, 2)
        for cid in drogue_chutes:
            vb.set_stage(cid, 1, 1)
        for cid in main_chutes:
            vb.set_stage(cid, 0, 0)

        craft = jcall(vb.get_craft)
        for p in craft["parts"]:
            if p["part_name"] == "HeatShield2":
                vb.set_module_staging_enabled(p["craft_id"], "ModuleDecouple", False)
            if p["attach_mode"] == "STACK" and p["parent"] is not None:
                vb.set_part_tuning(p["craft_id"], "Grandparent", True)

        vb.finalize_staging()
        val = jcall(vb.validate_craft)
        if not val.get("valid"):
            raise RuntimeError(f"Craft invalid: {val}")
        print(vb.save_craft(craft_name))
    finally:
        conn.close()


if __name__ == "__main__":
    build()
