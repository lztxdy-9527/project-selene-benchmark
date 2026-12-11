"""Assemble the SELENE rescue craft through the issued public VAB tools."""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable


def call(*args):
    cmd = [PY, "-I", "-B", "-X", "utf8", str(ROOT / "public" / "practice.py"), "vab", *map(str, args)]
    done = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    out = done.stdout.strip()
    if done.returncode != 0 or not out.startswith("{"):
        raise RuntimeError(f"{args}: rc={done.returncode} out={out[:400]} err={done.stderr[:400]}")
    return json.loads(out)


def build(name):
    root = call("new", name, "mk1-3pod")["craft_id"]

    # Nose stack: probe core (control + charge) and open size1 docking port.
    probe = call("attach-stack", root, "top", "HECS2.ProbeCore", "bottom")["craft_id"]
    dport = call("attach-stack", probe, "top", "dockingPort2", "bottom")["craft_id"]

    # Reentry stack below the command pod.
    shield = call("attach-stack", root, "bottom", "HeatShield2", "top")["craft_id"]
    sep_capsule = call("attach-stack", shield, "bottom", "Decoupler.2", "top")["craft_id"]
    rcs_tank = call("attach-stack", sep_capsule, "bottom", "RCSTank1-2", "top")["craft_id"]

    # Upper stage: one Jumbo-64 + vacuum Poodle.
    upper_tank = call("attach-stack", rcs_tank, "bottom", "Rockomax64.BW", "top")["craft_id"]
    upper_engine = call("attach-stack", upper_tank, "bottom", "liquidEngineMainsail.v2", "top")["craft_id"]

    # Interstage, 2.5 -> 3.75 m adapter, then four big tanks and a cluster engine.
    sep_booster = call("attach-stack", upper_engine, "bottom", "Decoupler.2", "top")["craft_id"]
    adapter = call("attach-stack", sep_booster, "bottom", "Size3To2Adapter.v2", "top")["craft_id"]
    lower_tank1 = call("attach-stack", adapter, "bottom", "Size3LargeTank", "top")["craft_id"]
    lower_tank2 = call("attach-stack", lower_tank1, "bottom", "Size3LargeTank", "top")["craft_id"]
    lower_tank3 = call("attach-stack", lower_tank2, "bottom", "Size3LargeTank", "top")["craft_id"]
    lower_tank4 = call("attach-stack", lower_tank3, "bottom", "Size3LargeTank", "top")["craft_id"]
    lower_engine = call("attach-stack", lower_tank4, "bottom", "Size3EngineCluster", "top")["craft_id"]

    surface = []
    for x, z, nx, nz in ((1.25, 0, 1, 0), (0, 1.25, 0, 1), (-1.25, 0, -1, 0), (0, -1.25, 0, -1)):
        surface.append(call("attach-surface", upper_tank, "RCSBlock.v2",
                            x, 1.0, z, nx, 0, nz, 0)["craft_id"])
    for x, z, nx, nz in ((1.1, 0, 1, 0), (0, 1.1, 0, 1), (-1.1, 0, -1, 0), (0, -1.1, 0, -1)):
        surface.append(call("attach-surface", root, "parachuteRadial",
                            x, 0.35, z, nx, 0, nz, 0)["craft_id"])
    rtg = call("attach-surface", root, "rtg", 0, -0.15, 1.15, 0, 0, 1, 0)["craft_id"]

    # Stages count down: 4 launch, 3 booster separation + upper ignition, 2 capsule sep.
    stages = {
        lower_engine: (4, -1), sep_booster: (3, 3), upper_engine: (3, -1),
        sep_capsule: (2, 2), dport: (-1, -1), probe: (-1, -1),
        rtg: (-1, -1),
    }
    for part in surface:
        stages[part] = (-1, -1)
    for part, (activation, decouple) in stages.items():
        call("set-stage", part, activation, decouple)

    print(json.dumps(call("validate"), ensure_ascii=False)[:2000])
    craft = call("read")
    print(json.dumps({"name": craft["name"], "part_count": craft["part_count"],
                      "connected": craft["connected"]}, ensure_ascii=False))
    print(json.dumps(call("save", name), ensure_ascii=False))
    return {"root": root, "probe": probe, "dport": dport, "shield": shield,
            "sep_capsule": sep_capsule, "rcs_tank": rcs_tank, "upper_tank": upper_tank,
            "upper_engine": upper_engine, "sep_booster": sep_booster, "adapter": adapter,
            "lower_tank1": lower_tank1, "lower_tank2": lower_tank2,
            "lower_tank3": lower_tank3, "lower_tank4": lower_tank4,
            "lower_engine": lower_engine, "surface": surface, "rtg": rtg}


if __name__ == "__main__":
    print(json.dumps(build(sys.argv[1]), ensure_ascii=False))
