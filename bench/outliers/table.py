"""The table of the study from analysis.json: per cloud, for no rule (-1), the rule of 0.16.1 (0), the group rule
with the limit of each tile (5) and the rule measured (9), over its zooms: blobs (the largest one's diameter),
new holes, and the pixels where 512 px tiles disagree with the 256 px tiles of the next zoom."""
import json, os
OUT = os.environ.get("OUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
rows = json.load(open(os.path.join(OUT, "analysis.json")))
labels = {-1: "no rule", 0: "0.16.1", 5: "groups, tile limit", 9: "rule"}
clouds = []
for r in rows:
    if r["cloud"] not in clouds: clouds.append(r["cloud"])
print("| cloud (zooms, opaque px) | " + " | ".join(labels.values()) + " |")
print("|---|" + "---|" * len(labels))
for c in clouds:
    rs = [r for r in rows if r["cloud"] == c]
    zs = sorted({r["z"] for r in rs})
    cells = []
    for v in labels:
        x = [r for r in rs if r["v"] == v]
        cells.append(f"{sum(r['blobs'] for r in x)}({max(r['maxd'] for r in x)}) h{sum(r['holes'] for r in x)} "
                     f"d{sum(r['disagree'] for r in x)}")
    op = sum(r["opaque"] for r in rs if r["v"] == -1)
    print(f"| {c} (z{zs[0]}-{zs[-1]}, {op / 1e6:.1f}M) | " + " | ".join(cells) + " |")
