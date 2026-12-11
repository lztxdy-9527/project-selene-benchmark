"""Check the public package without starting the simulator."""
import csv
import hashlib
import json
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
allowed_roots = {"README.md", "LICENSE", ".gitignore", "rules", "results",
                 "submissions", "telemetry", "scripts"}
allowed_types = {".py", ".md", ".json", ".csv", ".txt", ".craft"}
private_location = re.compile(r"(?i)\b[A-Z]:[\\/]|\x66ile://|/(?:home|Users)/[^/\s]+/|"
                              r"\b(?:192\.168\.|10\.|172\.(?:1[6-9]|2\d|3[01])\.)\d{1,3}\.\d{1,3}")
credential = re.compile(r"(?i)sk-[A-Za-z0-9_-]{20,}|AIza[0-9A-Za-z_-]{30,}|"
                        r"gh[pousr]_[A-Za-z0-9_]{12,}|github_pat_[A-Za-z0-9_]{20,}|"
                        r"xox[baprs]-[A-Za-z0-9-]+|Bearer\s+[A-Za-z0-9._~+/-]{8,}|"
                        r"(?:api[_-]?key|password|cookie|token)\s*[:=]\s*[\x22\x27]?[A-Za-z0-9._~+/-]{8,}")
email = re.compile(r"(?i)\b[A-Z0-9._%+-]+@[A-Z0-9.-]+\.[A-Z]{2,}\b")
private_file = re.compile(r"(?i)(?:^|/)(?:GameData|__pycache__|vendor|\.env)(?:/|$)|"
                          r"(?:conversation|transcript|rollout|session-log|credentials)")
def load(name):
    return json.loads((root / name).read_text(encoding="utf-8-sig"))

def package_files():
    for path in root.rglob("*"):
        rel = path.relative_to(root)
        if rel.parts[0] == ".git":
            continue
        if path.is_symlink():
            raise ValueError(f"Unexpected link: {rel}")
        if not path.is_file():
            continue
        assert rel.parts[0] in allowed_roots, rel
        assert path.suffix.lower() in allowed_types or len(rel.parts) == 1, rel
        assert not private_file.search(rel.as_posix()), rel
        yield path, rel

def main():
    size = 0
    for path, rel in package_files():
        raw = path.read_bytes()
        size += len(raw)
        assert b"\x00" not in raw and len(raw) < 10_000_000, rel
        if rel.parts[0] == "telemetry":
            assert len(raw) < 5_000_000, rel
        text = raw.decode("utf-8-sig")
        for label, pattern in (("credentials", credential), ("machine paths", private_location), ("email", email)):
            hit = pattern.search(text)
            if hit:
                line = text.count("\n", 0, hit.start()) + 1
                raise ValueError(f"{rel}:{line}: {label}")
        if path.suffix == ".py":
            compile(text, rel.as_posix(), "exec")
    assert size < 50_000_000
    seats = load("submissions/manifest.json")
    assert len(seats) == len({r["seat"] for r in seats}) == 12
    for seat in seats:
        assert seat["published_files"]
        for file in seat["published_files"]:
            raw = (root / "submissions" / seat["seat"] / file["file"]).read_bytes()
            assert hashlib.sha256(raw).hexdigest() == file["public_sha256"], file["file"]
    with (root / "results/qualifier_leaderboard.csv").open(encoding="utf-8") as stream:
        leaderboard = list(csv.DictReader(stream))
    assert len(leaderboard) == 12
    for row in leaderboard:
        assert int(row["a_points"]) + int(row["b_points"]) == int(row["total"])
    finals = load("results/finals_lunar_summary.json")
    assert len(finals["ranking"]) == 6 and len(finals["valid_runs"]) == 18
    readme = (root / "README.md").read_text(encoding="utf-8")
    for phrase in ("KSP", "1.12.5", "RSS", "HungerG", "阶跃星辰", "@ZipZipPipe", "@zipzippie", "@喵老大", "NASA", "公有领域"):
        assert phrase in readme, phrase
    print(f"Verified 12 qualifying submissions and 18 final runs ({size:,} bytes).")

if __name__ == "__main__":
    main()
