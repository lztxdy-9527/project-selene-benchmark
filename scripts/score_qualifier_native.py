"""Independent post-run scoring from archived native evidence. Never connects to KSP."""
from collections import Counter
from hashlib import sha256
import argparse
import json
import math
from pathlib import Path
import re

CREW = ("Valentina Kerman", "Bill Kerman", "Bob Kerman")
WEIGHTS = dict(launched=5, orbit=15, approach=15, dock=20, transfer=15,
               separation=5, entry=10, recovery=15)


def blocks(text, name, depth):
    tabs = "\t" * depth
    return re.findall(rf"(?ms)^{tabs}{name}\n{tabs}\{{\n(.*?)^{tabs}\}}[ \t]*$", text)


def fields(text, name, depth):
    return re.findall(rf"(?m)^{chr(9)*depth}{name} = (.*)$", text)


def value(text, name, depth):
    return next(iter(fields(text, name, depth)), None)


def snapshot(text):
    game, = blocks(text, "GAME", 0)
    flight, = blocks(game, "FLIGHTSTATE", 1)
    vessels = []
    for raw in blocks(flight, "VESSEL", 2):
        if value(raw, "type", 3) == "SpaceObject":
            continue
        parts = {}
        for part in blocks(raw, "PART", 3):
            uid = value(part, "uid", 4)
            if not uid or uid in parts:
                raise ValueError("Missing or duplicate native part UID.")
            persistent = value(part, "persistentId", 4)
            stable = "p:" + persistent if persistent not in (None, "", "0") else "u:" + uid
            docks = [(value(m, "state", 5), value(m, "dockUId", 5))
                     for m in blocks(part, "MODULE", 4)
                     if value(m, "name", 5) == "ModuleDockingNode"]
            parts[uid] = dict(key=stable, name=value(part, "name", 4),
                              crew=fields(part, "crew", 4), docks=docks)
        keys = {part["key"] for part in parts.values()}
        if len(keys) != len(parts):
            raise ValueError("Duplicate persistent part identity in one vessel.")
        vessels.append(dict(id=value(raw, "pid", 3), name=value(raw, "name", 3), parts=parts,
                            keys=keys, state=value(raw, "sit", 3), site=value(raw, "launchedFrom", 3)))
    roster = [(value(k, "name", 3), value(k, "state", 3))
              for group in blocks(game, "ROSTER", 1) for k in blocks(group, "KERBAL", 2)]
    return vessels, roster


def choose(vessels, selector):
    matches = [v for v in vessels if selector in (v["name"], v["id"])]
    return matches[0] if len(matches) == 1 else None


def seats(vessels):
    records = [(name, part["key"]) for v in vessels for part in v["parts"].values() for name in part["crew"]]
    count = Counter(name for name, _ in records)
    return {name: part for name, part in records if count[name] == 1}


def port(vessel, key):
    found = [(uid, p["docks"]) for uid, p in vessel["parts"].items() if p["key"] == key and p["docks"]]
    return found[0] if len(found) == 1 else (None, [])


def locked_pair(vessels, station_port, candidate_ports):
    for v in vessels:
        uid, dock = port(v, station_port)
        for state, peer in dock:
            target = v["parts"].get(peer)
            if state and state.startswith("Docked") and target and target["key"] in candidate_ports:
                if any(s and s.startswith("Docked") and other == uid for s, other in target["docks"]):
                    return v, target["key"]
    return None, None


def read_archive(root, index):
    scope = index["scope"]
    if scope not in {"native_run", "native_replay", "synthetic"}:
        raise ValueError("Unknown source scope.")
    used = {}

    def load(ref):
        name = ref["file"]
        path = (root / name).resolve()
        if not path.is_relative_to(root) or path == root:
            raise ValueError("Evidence must stay inside its archive.")
        data = path.read_bytes()
        actual = sha256(data).hexdigest()
        if actual != ref["sha256"]:
            raise ValueError(f"Evidence digest mismatch: {name}")
        used[name] = actual
        return data.decode("utf-8-sig").replace("\r\n", "\n")

    def js(ref):
        return [json.loads(line) for line in load(ref).splitlines() if line.strip()]

    def sfs(ref):
        return snapshot(load(ref))

    out = {key: dict(points=None, possible=weight, status="missing_or_not_reached")
           for key, weight in WEIGHTS.items()}

    def award(key, amount=None, **witness):
        points = WEIGHTS[key] if amount is None else amount
        out[key].update(points=points, status="verified" if points == WEIGHTS[key] else "verified_partial",
                        witness=witness)

    def altitude(row):
        return row.get("altitude_m",row.get("mean_altitude_m",0))

    ground = index.get("ground")
    launcher = None
    if ground:
        launcher = choose(sfs(ground["snapshot"])[0], ground["vessel"])
        series = js(ground["samples"])
        baselines = [s for s in series if s.get("situation") == "pre_launch"]
        # Distinguish real motion from the one-frame zero-thrust/staging state seen in old trials.
        if launcher and launcher["state"] == "PRELAUNCH" and launcher["site"] in {"LaunchPad", "Runway"} and baselines:
            base = baselines[-1]
            downstream = [
                s for s in series if s.get("ut", -1) > base["ut"] and s.get("body", ground.get("body")) == "Earth"
                and s.get("situation") in {"flying", "sub_orbital", "orbiting"}
                and (altitude(s) > altitude(base)
                     or s.get("surface_altitude_m",0) > base.get("surface_altitude_m",0))]
            # Actual movement is evidence. Propulsion type, site and ascent attitude do not alter points.
            if len({s["ut"] for s in downstream}) >= 2 and (
               any(s.get("vertical_speed_mps",0)>0 for s in downstream)
               or any(altitude(y)>altitude(x) for x,y in zip(downstream,downstream[1:]))):
                award("launched", site=launcher["site"], vessel=launcher["id"], first_ut=downstream[0]["ut"])

    orbit = index.get("orbit")
    if orbit and launcher:
        payload = choose(sfs(orbit["snapshot"])[0], orbit["vessel"])
        series = js(orbit["samples"])
        if payload and payload["keys"] & launcher["keys"] and payload["state"] == "ORBITING":
            start = None
            for row in series:
                ok = (row.get("body")=="Earth" and row.get("situation")=="orbiting"
                      and min(row["pe_m"],row["ap_m"])>row["atmosphere_m"])
                start = (row["ut"] if start is None else start) if ok else None
                if start is not None and row["ut"]-start>=7.8:
                    award("orbit", vessel=payload["id"], start_ut=start, final_ut=row["ut"])
                    break

    station_spec = index.get("station")
    approach = index.get("approach")
    station = chaser = None
    if station_spec:
        station = choose(sfs(station_spec["snapshot"])[0], station_spec["vessel"])
    if station and approach:
        before, _ = sfs(approach["snapshot"])
        near_station = choose(before, approach.get("station", station_spec["vessel"]))
        chaser = choose(before, approach["vessel"])
        target_port = "p:"+str(station_spec["port_persistent_id"])
        valid_pair = (near_station and port(station,target_port)[0] and port(near_station,target_port)[0] and chaser and
                       near_station["id"]!=chaser["id"] and not (near_station["keys"] & chaser["keys"]))
        if valid_pair:
            count = 0
            previous = None
            for row in js(approach["samples"]):
                if previous and .02 < (dt:=row["ut"]-previous["ut"]) < 1:
                    delta = math.dist(row["relative_vector"], previous["relative_vector"])
                    frame = row.get("frame")
                    prev_frame = previous.get("frame")
                    valid_frame = isinstance(frame, str) and bool(frame.strip())
                    if valid_frame and frame == prev_frame and row["gap_m"]<=200 and delta/dt<=3:
                        count += 1
                    else:
                        count = 0
                    if count>=3:
                        award("approach", paired_vessels=[near_station["id"],chaser["id"]], final_ut=row["ut"])
                        break
                else:
                    count = 0
                previous = row
        else:
            chaser = None

    transferred = set()
    recovered = set()
    paired_port = None
    if chaser and index.get("lock"):
        participant_ports = {p["key"] for p in chaser["parts"].values() if p["docks"]}
        locked, paired_port = locked_pair(sfs(index["lock"])[0], target_port, participant_ports)
        if locked:
            award("dock", station_port=target_port, participant_port=paired_port)
            original_seats = seats([station])
            for ref in index.get("transfers", []):
                stage, _ = sfs(ref)
                merged, _ = locked_pair(stage, target_port, {paired_port})
                if not merged:
                    continue
                actual = seats(stage)
                for name in CREW:
                    seat = actual.get(name)
                    if name in original_seats and seat in merged["keys"] and seat in chaser["keys"] - station["keys"]:
                        transferred.add(name)
            if transferred:
                award("transfer", 5*len(transferred), names=sorted(transferred))

    separated = False
    if paired_port and (split:=index.get("separation")):
        rows, _ = sfs(split["snapshot"])
        stay = next((v for v in rows if port(v,target_port)[0]),None)
        leave = next((v for v in rows if port(v,paired_port)[0]),None)
        trace = js(split["samples"])
        if stay and leave and stay["id"]!=leave["id"]:
            ports = port(stay,target_port)[1]+port(leave,paired_port)[1]
            if all(not status or not status.startswith("Docked") for status,_ in ports) and any(
                    r.get("event")=="physical_departure_clearance" and r["gap_m"]>15 for r in trace):
                stay_seats, leave_seats = seats([stay]), seats([leave])
                if not (transferred & stay_seats.keys()) and transferred<=leave_seats.keys():
                    award("separation", station=stay["id"], departing=leave["id"])
                    separated = True

    for entry in index.get("entries", []):
        capsule = choose(sfs(entry["snapshot"])[0], entry["vessel"])
        if not (separated and capsule and capsule["keys"] & chaser["keys"]
                and transferred & seats([capsule]).keys()):
            continue
        data = js(entry["samples"])
        for a,b in zip(data,data[1:]):
            if (a["body"]==b["body"]=="Earth" and b["ut"]>a["ut"]
                and a["altitude_m"]>=b["atmosphere_m"]>b["altitude_m"]
                and b["speed_mps"]>0 and math.isfinite(b["temperature_k"])):
                award("entry", vessel=capsule["id"], crossing_ut=b["ut"])
                break

    for recovery in index.get("recoveries", []):
        landed, _ = sfs(recovery["touchdown"])
        after, roster = sfs(recovery["roster"])
        craft = choose(landed,recovery["vessel"])
        if not (separated and craft and craft["keys"] & chaser["keys"]
                and craft["state"] in {"LANDED","SPLASHED"} and not choose(after,craft["id"])):
            continue
        log = load(recovery["log"])
        observed = js(recovery["samples"])
        if "[VesselRecovery]" not in log or not any(
                r.get("event")=="native_recovery_bound" and r.get("vessel_id")==craft["id"]
                and r.get("body")=="Earth" and r.get("settled") is True for r in observed):
            continue
        status_count = Counter(name for name,_ in roster)
        recovered.update(name for name,state in roster if state=="Available" and status_count[name]==1
                         and name in transferred and name in seats(landed) and seats(landed)[name] in craft["keys"]
                         and name not in seats(after))
    if recovered:
        award("recovery",5*len(recovered),names=sorted(recovered))

    for stage, failure in index.get("confirmed_failures", {}).items():
        if stage in out and out[stage]["points"] is None:
            load(failure["raw"])
            out[stage].update(points=0,status="confirmed_failed",reason=failure["reason"])
    return dict(scope=scope, case=index["case"], weights=WEIGHTS, total_possible=100,
                verified_result_points=sum(v["points"] or 0 for v in out.values()),
                official_or_released_score=None, items=out, raw_digests=used,
                compliance=index.get("compliance",{"status":"pending_independent_review"}))


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive",type=Path)
    args=p.parse_args()
    path=args.archive.resolve()
    idx=json.loads((path/"result-index.json").read_text(encoding="utf-8-sig"))
    print(json.dumps(read_archive(path,idx),ensure_ascii=False,indent=2))
