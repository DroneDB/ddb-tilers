"""The study's table from analysis3.json: per cloud, summed over its zooms, for each rule: blobs (largest
diameter), holes of the regular coverage, tile disagreement."""
import json, os, sys
OUT = os.environ.get("OUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
rows = json.load(open(os.path.join(OUT, "analysis.json")))
rules = os.environ.get("RULES", "-1,0,rule").split(",")
names = {"-1": "no rule", "0": "0.16.1", "rule": "rule measured"}
clouds = []
for r in rows:
    if r["cloud"] not in clouds: clouds.append(r["cloud"])
print("| cloud (zooms, regular px) | " + " | ".join(names.get(v, v) for v in rules) + " |")
print("|---|" + "---|" * len(rules))
for c in clouds:
    rs = [r for r in rows if r["cloud"] == c]
    zs = sorted({r["z"] for r in rs})
    cells = []
    for v in rules:
        x = [r for r in rs if r["v"] == v]
        if not x: cells.append("-"); continue
        cells.append(f"{sum(r['blobs'] for r in x)}({max(r['maxd'] for r in x)}) h{sum(r['holes'] for r in x)} d{sum(r['disagree'] for r in x)}")
    cov = sum(r["cover"] for r in rs if r["v"] == rules[0])
    print(f"| {c} (z{zs[0]}-{zs[-1]}, {cov / 1e6:.1f}M) | " + " | ".join(cells) + " |")
