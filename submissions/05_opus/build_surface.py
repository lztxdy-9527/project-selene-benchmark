"""Second half of the generator: radial chutes and RCS blocks (run after build_craft.py)."""
import json, subprocess, sys
NAME = sys.argv[1] if len(sys.argv) > 1 else "SeleneA4"
ids = json.load(open(f"{NAME}-ids.json"))
skip_first_chute = len(sys.argv) > 2
def vab(*args):
    out = subprocess.run(["python3", "practice.py", "vab", *map(str, args)], capture_output=True, text=True)
    d = json.loads(out.stdout.strip())
    if isinstance(d, dict) and d.get("status") in ("blocked", "error"):
        raise SystemExit(f"blocked {args}: {d}")
    print(args[1:3], d.get("craft_id"), d.get("position"), flush=True)
    return d
dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
for i, (x, z) in enumerate(dirs):
    if i == 0 and skip_first_chute:
        continue
    vab("attach-surface", ids["pod"], "parachuteRadial", 0.9 * x, 0.2, 0.9 * z, x, 0, z, 0)
for (x, z) in dirs:
    vab("attach-surface", ids["mono"], "RCSBlock.v2", 1.25 * x, 0, 1.25 * z, x, 0, z, 0)
for (x, z) in dirs:
    vab("attach-surface", ids["tank2"], "RCSBlock.v2", 1.25 * x, -3.0, 1.25 * z, x, 0, z, 0)
# staging: Mammoth=3, stage-1 decoupler=2, Poodle=1 (capsule decoupler/chutes are fired by part calls)
vab("set-stage", ids["eng1"], 3, 2)  # re-applied after the RTGs (editor re-sorts)
vab("set-stage", ids["dec_s1"], 2, 2)
vab("set-stage", ids["eng2"], 1, 0)
# power for the day-long pad wait and phasing coast: two PB-NUK RTGs on the Rockomax64
vab("attach-surface", ids["tank2"], "rtg", 0.884, 2.5, 0.884, 0.7071, 0, 0.7071, 0)
vab("attach-surface", ids["tank2"], "rtg", -0.884, 2.5, -0.884, -0.7071, 0, -0.7071, 0)
vab("set-stage", ids["eng1"], 3, 2)
