import json, os, subprocess, sys
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
PY = sys.executable
VAB = 'public/vab.py'

def call(*args):
    cmd = [PY, '-I', '-B', '-X', 'utf8', VAB, '--sandbox', 'sandbox.json'] + [str(x) for x in args]
    p = subprocess.run(cmd, cwd=ROOT, text=True, encoding='utf-8', stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    print(p.stdout, flush=True)
    if p.returncode:
        raise RuntimeError('VAB command failed: ' + ' '.join(cmd))
    lines = [x for x in p.stdout.splitlines() if x.strip()]
    return json.loads(lines[-1])

def stack(parent, pnode, child, cnode):
    return call('attach-stack', parent, pnode, child, cnode)

def surface(parent, child, pos, normal, roll=0):
    return call('attach-surface', parent, child, *pos, *normal, roll)

pod = call('new', 'rescue-v1', 'mk1-3pod')['craft_id']
dock = stack(pod, 'top', 'dockingPort2', 'bottom')['craft_id']
probe = stack(pod, 'bottom', 'HECS2.ProbeCore', 'top')['craft_id']
shield = stack(probe, 'bottom', 'HeatShield2', 'top')['craft_id']
capdec = stack(shield, 'bottom', 'Decoupler.2', 'top')['craft_id']
utank = stack(capdec, 'bottom', 'Rockomax32.BW', 'top')['craft_id']
ueng = stack(utank, 'bottom', 'liquidEngine2-2.v2', 'top')['craft_id']
stagedec = stack(ueng, 'bottom', 'Decoupler.2', 'top')['craft_id']
adapter = stack(stagedec, 'bottom', 'Size3To2Adapter.v2', 'top')['craft_id']
ltank1 = stack(adapter, 'bottom', 'Size3LargeTank', 'top')['craft_id']
ltank2 = stack(ltank1, 'bottom', 'Size3LargeTank', 'top')['craft_id']
ltank3 = stack(ltank2, 'bottom', 'Size3LargeTank', 'top')['craft_id']
leng = stack(ltank3, 'bottom', 'Size3EngineCluster', 'top')['craft_id']

# Four main parachutes on the command pod.
for i, (pos, normal) in enumerate([
    ((1.00, 0.45, 0), (1, 0, 0)), ((-1.00, 0.45, 0), (-1, 0, 0)),
    ((0, 0.45, 1.00), (0, 0, 1)), ((0, 0.45, -1.00), (0, 0, -1))]):
    surface(pod, 'parachuteRadial', pos, normal, i * 90)
# RCS and monopropellant near the orbital stage's center of mass.
for i, (pos, normal) in enumerate([
    ((1.25, 0, 0), (1, 0, 0)), ((-1.25, 0, 0), (-1, 0, 0)),
    ((0, 0, 1.25), (0, 0, 1)), ((0, 0, -1.25), (0, 0, -1))]):
    surface(utank, 'RCSBlock.v2', pos, normal, i * 90)
for pos, normal in [((1.25, 1.2, 0), (1, 0, 0)), ((-1.25, 1.2, 0), (-1, 0, 0))]:
    surface(utank, 'RCSFuelTank', pos, normal)
for pos, normal in [((0, 1.2, 1.25), (0, 0, 1)), ((0, 1.2, -1.25), (0, 0, -1))]:
    surface(utank, 'batteryBank', pos, normal)
# Static solar charging for long phasing warps and two drogues for descent.
for i, (pos, normal) in enumerate([
    ((1.25, -1.2, 0), (1, 0, 0)), ((-1.25, -1.2, 0), (-1, 0, 0)),
    ((0, -1.2, 1.25), (0, 0, 1)), ((0, -1.2, -1.25), (0, 0, -1))]):
    surface(utank, 'solarPanels5', pos, normal, i * 90)
surface(pod, 'radialDrogue', (0.75, 0.8, 0), (1, 0, 0))
surface(pod, 'radialDrogue', (-0.75, 0.8, 0), (-1, 0, 0), 180)
# Basic aerodynamic stabilization on the first stage.
for i, (pos, normal) in enumerate([
    ((1.875, -2.5, 0), (1, 0, 0)), ((-1.875, -2.5, 0), (-1, 0, 0)),
    ((0, -2.5, 1.875), (0, 0, 1)), ((0, -2.5, -1.875), (0, 0, -1))]):
    surface(ltank3, 'basicFin', pos, normal, i * 90)

# Keep the lower decoupler out of staging so the first stage only ignites Mammoth.
call('set-stage', stagedec, -1, -1)
call('save', 'rescue-v1')
print(json.dumps({'ids': {'pod':pod,'dock':dock,'probe':probe,'shield':shield,'capdec':capdec,'utank':utank,'ueng':ueng,'stagedec':stagedec,'adapter':adapter,'ltank1':ltank1,'ltank2':ltank2,'ltank3':ltank3,'leng':leng}}, indent=2))
