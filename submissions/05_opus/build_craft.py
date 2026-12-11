"""Generator for the SELENE craft via the approved native VABBuilder commands.
Run from the project root: python3 answer/answer-vN/build_craft.py NAME"""
import json, subprocess, sys
NAME = sys.argv[1] if len(sys.argv) > 1 else "SeleneA4"

def vab(*args):
    out = subprocess.run(["python3", "practice.py", "vab", *map(str, args)], capture_output=True, text=True)
    txt = out.stdout.strip()
    try:
        d = json.loads(txt)
    except ValueError:
        raise SystemExit(f"bad reply {args}: {txt} {out.stderr}")
    if isinstance(d, dict) and d.get("status") in ("blocked", "error"):
        raise SystemExit(f"blocked {args}: {d}")
    return d

root = vab("new", NAME, "mk1-3pod")["craft_id"]
ids = {"pod": root}
def stack(parent, pnode, part, cnode, key):
    d = vab("attach-stack", ids[parent], pnode, part, cnode)
    ids[key] = d["craft_id"]
    print(key, part, d["craft_id"], d.get("position"))
    return d

stack("pod", "top", "dockingPort2", "bottom", "port")
stack("pod", "bottom", "HeatShield2", "top", "shield")
stack("shield", "bottom", "Decoupler.2", "top", "dec_cap")
stack("dec_cap", "bottom", "probeStackLarge", "top", "core")
stack("core", "bottom", "batteryBankLarge", "top", "batt")
stack("batt", "bottom", "RCSTank1-2", "top", "mono")
stack("mono", "bottom", "Rockomax64.BW", "top", "tank2")
stack("tank2", "bottom", "liquidEngine2-2.v2", "top", "eng2")
stack("eng2", "bottom", "Decoupler.2", "top", "dec_s1")
stack("dec_s1", "bottom", "Size3To2Adapter.v2", "top", "adapt")
stack("adapt", "bottom", "Size3LargeTank", "top", "tank1a")
stack("tank1a", "bottom", "Size3LargeTank", "top", "tank1b")
stack("tank1b", "bottom", "Size3LargeTank", "top", "tank1c")
stack("tank1c", "bottom", "Size3EngineCluster", "top", "eng1")
json.dump(ids, open(f"{NAME}-ids.json", "w"))
