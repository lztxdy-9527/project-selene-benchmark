import sys
import subprocess
import json
import math


def vab(*args):
    out = subprocess.check_output(
        [sys.executable, '-I', '-B', '-X', 'utf8', 'public/vab.py', '--sandbox', 'sandbox.json', *args],
        text=True, encoding='utf-8'
    )
    return json.loads(out)


def fmt(x):
    if abs(x) < 1e-6:
        x = 0.0
    return f"{x:.6f}"


def stack(parent_id, parent_node, child_part, child_node):
    res = vab('attach-stack', str(parent_id), parent_node, child_part, child_node)
    return res['craft_id']


def srf(parent_id, child_part, x, y, z, nx, ny, nz, roll=0.0):
    res = vab('attach-surface', str(parent_id), child_part,
              fmt(x), fmt(y), fmt(z), fmt(nx), fmt(ny), fmt(nz), fmt(roll))
    return res['craft_id']


def stage(part_id, act, dec=-1):
    return vab('set-stage', str(part_id), str(act), str(dec))


def main():
    pod = vab('new', 'selene-rescue-v6', 'mk1-3pod')['craft_id']
    probe = stack(pod, 'top', 'probeStackSmall', 'bottom')
    stack(probe, 'top', 'dockingPort2', 'bottom')

    for i in range(3):
        ang = i * 2 * math.pi / 3
        ca, sa = math.cos(ang), math.sin(ang)
        p = srf(pod, 'parachuteRadial', 0.90 * ca, 0.45, 0.90 * sa, 0.936 * ca, 0.35, 0.936 * sa, 0)
        stage(p, 0, -1)

    for i in range(2):
        ang = (i * math.pi) + math.pi / 6
        ca, sa = math.cos(ang), math.sin(ang)
        p = srf(pod, 'radialDrogue', 1.05 * ca, 0.05, 1.05 * sa, 0.936 * ca, 0.35, 0.936 * sa, 0)
        stage(p, 1, -1)

    hs = stack(pod, 'bottom', 'HeatShield2', 'top')
    stage(hs, -1, -1)
    dec_sm = stack(hs, 'bottom', 'Decoupler.2', 'top')
    stage(dec_sm, 2, 2)

    rw = stack(dec_sm, 'bottom', 'asasmodule1-2', 'top')
    rcs_tank = stack(rw, 'bottom', 'RCSTank1-2', 'top')
    sm_tank = stack(rcs_tank, 'bottom', 'Rockomax16.BW', 'top')
    poodle = stack(sm_tank, 'bottom', 'liquidEngine2-2.v2', 'top')
    stage(poodle, 3, -1)

    for i in range(4):
        ang = i * math.pi / 2
        ca, sa = math.cos(ang), math.sin(ang)
        srf(sm_tank, 'RCSBlock.v2', 1.25 * ca, 0.2, 1.25 * sa, ca, 0, sa, 0)

    for i in range(4):
        ang = i * math.pi / 2 + math.pi / 4
        ca, sa = math.cos(ang), math.sin(ang)
        srf(rcs_tank, 'solarPanels5', 1.25 * ca, 0.0, 1.25 * sa, ca, 0, sa, 0)
    for i in range(2):
        ang = i * math.pi
        ca, sa = math.cos(ang), math.sin(ang)
        srf(rcs_tank, 'ksp.r.largeBatteryPack', 1.25 * ca, -0.2, 1.25 * sa, ca, 0, sa, 0)

    dec2 = stack(poodle, 'bottom', 'Decoupler.2', 'top')
    stage(dec2, 4, 4)
    adp = stack(dec2, 'bottom', 'Size3To2Adapter.v2', 'top')
    s2_tank = stack(adp, 'bottom', 'Size3LargeTank', 'top')
    rhino = stack(s2_tank, 'bottom', 'Size3AdvancedEngine', 'top')
    stage(rhino, 5, -1)

    dec1 = stack(rhino, 'bottom', 'Decoupler.3', 'top')
    stage(dec1, 6, 6)
    s1_tank1 = stack(dec1, 'bottom', 'Size3LargeTank', 'top')
    s1_tank2 = stack(s1_tank1, 'bottom', 'Size3LargeTank', 'top')
    mammoth = stack(s1_tank2, 'bottom', 'Size3EngineCluster', 'top')
    stage(mammoth, 7, -1)

    for i in range(4):
        ang = i * math.pi / 2 + math.pi / 4
        ca, sa = math.cos(ang), math.sin(ang)
        srf(s1_tank2, 'basicFin', 1.88 * ca, -2.5, 1.88 * sa, ca, 0, sa, 0)

    print(json.dumps(vab('validate'), ensure_ascii=False))
    print(json.dumps(vab('save', 'selene-rescue-v6'), ensure_ascii=False))


if __name__ == '__main__':
    main()
