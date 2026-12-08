"""Blobs, new holes and tile disagreement per cloud, zoom and rule, from the masks of runall.sh.
blobs: opaque islands (8-connected) of 200 to 20000 px holding at most 12 points (a few points drawn as
large discs, apart from the cloud), with the largest one's equivalent diameter; holes: pixels opaque
without any outlier rule that are transparent with the rule and enclosed (a transparent area of at
most 5000 px that does not touch the border of the rendered window); disagree: pixels where the 512 px
tiles of z-1 differ from the 256 px tiles of z."""
import json, math, os, sys
import numpy as np
sys.argv = [sys.argv[0]]
from measure import label
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("OUT", os.path.join(HERE, "out"))

def load(n, z, v):
    f = np.load(os.path.join(OUT, "masks", f"{n}-z{z}-v{v}.npz"))
    shape = tuple(f["shape"])
    return np.unpackbits(f["bits"])[: shape[0] * shape[1]].reshape(shape).astype(bool)

res = {(r["cloud"], r["z"], r["variant"]): r for r in map(json.loads, open(os.path.join(OUT, "results.jsonl")))}
rows = []
for (c, z, v) in sorted({k for k in res}):
    if v == -2: continue
    anchors, base, m = load(c, z, -2), load(c, z, -1), load(c, z, v)
    lab, n = label(m, True)
    area = np.bincount(lab.ravel(), minlength=n + 1)
    pts = np.bincount(lab.ravel(), weights=anchors.ravel().astype(np.float64), minlength=n + 1)
    sel = [i for i in range(1, n + 1) if 200 <= area[i] <= 20000 and pts[i] <= 12]
    tl, tn = label(~m, False)
    border = np.unique(np.concatenate([tl[0], tl[-1], tl[:, 0], tl[:, -1]]))
    ta = np.bincount(tl.ravel(), minlength=tn + 1)
    enclosed = np.zeros(tn + 1, bool); enclosed[1:] = ta[1:] <= 5000; enclosed[border] = False
    holes = int((base & ~m & enclosed[tl]).sum())
    rows.append(dict(cloud=c, z=z, v=v, blobs=len(sel), maxd=round(2 * math.sqrt(max(area[i] for i in sel) / math.pi)) if sel else 0,
                     holes=holes, disagree=res[(c, z, v)]["disagreePx"], opaque=int(m.sum()), tiles=res[(c, z, v)]["tiles"]))
json.dump(rows, open(os.path.join(OUT, "analysis.json"), "w"))
