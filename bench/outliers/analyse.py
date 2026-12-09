"""Blobs, holes and tile disagreement per cloud, zoom and rule (study of the stray points, bench/outliers).

From the mosaics of run.sh: the anchors (one pixel per point), the spacing of the cloud at each pixel (the
library's own, Cloud::Spacings), and the tiles of each rule.

- regular coverage: the discs the points draw without any rule (radius ceil(0.8 x distance to the 4th
  neighbour), 2 when that is at most 2.83 px or not found, at most 32) of the regular points only: those
  whose 4th neighbour is within 4 spacings of the cloud where they are (the spacing taken as at least
  2.83 px). A lone point far from the cloud (a stray, or one in a canopy gap) is not part of it.
- holes: pixels of the regular coverage (the regular points' discs capped at twice the spacing of their
  place) that a rule leaves transparent inside an area the cloud encloses (a transparent area of at most
  5000 px not touching the border): what a rule takes from the surface, not the empty area around a disc
  as wide as a gap.
- blobs: regions of one colour holding at most 3 points (one disc, or the visible part of it, or the discs
  of a small group of one colour) whose equivalent diameter is more than twice the diameter of the disc of
  a regular point at that place (2 x max(2, 0.8 x spacing) + 1), wherever they are; the largest one's
  diameter.
- disagree: pixels where the 512 px tiles of the zoom below differ (from the run).
A border of 40 px (the search of the rasterizer) around each mosaic is left out: its points lack neighbours.
"""
import ctypes, json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("OUT", os.path.join(HERE, "out"))
lab = ctypes.CDLL(os.path.join(OUT, "liblabel.so"))
P, I = ctypes.c_void_p, ctypes.c_int32
lab.label_eq.restype = I
lab.label_eq.argtypes = [P, I, I, P]
lab.kth_d2.restype = None
lab.kth_d2.argtypes = [P, I, I, I, I, P]
lab.draw_discs.restype = None
lab.draw_discs.argtypes = [P, I, I, P, P, P, I]
lab.label.restype = I
lab.label.argtypes = [P, I, I, I, P]
RULES = os.environ.get("RULES", "-1,0,rule").split(",")
B = 40


def load(n, z, v):
    return np.load(os.path.join(OUT, "masks", f"{n}-z{z}-v{v}.npz"))["rgba"]


def radius_of(d2):
    d = np.sqrt(d2.astype(np.float64))
    r = np.where((d2 == 0) | (d <= 2 * math.sqrt(2)), 2, np.ceil(0.8 * d))
    return np.minimum(r, 32).astype(np.int32)


def analyse(n, z, res):
    anchors = (load(n, z, "-2") != 0).astype(np.uint8)
    h, w = anchors.shape
    spacing = (load(n, z, "spacing") & 0xFFFFFF).astype(np.float64) / 100.0
    d2 = np.zeros((h, w), np.int32)
    lab.kth_d2(anchors.ctypes.data, h, w, 4, 40, d2.ctypes.data)
    ys, xs = np.nonzero(anchors)
    s = np.maximum(spacing[ys, xs], 2 * math.sqrt(2))
    regular = d2[ys, xs] <= (4 * s) ** 2
    # The regular discs, capped at twice the spacing of the place: the coverage of the cloud's regular
    # surface, not the area a gap-wide disc happened to cover
    rr = np.minimum(radius_of(d2[ys, xs]), np.ceil(2 * s).astype(np.int32))
    cover = np.zeros((h, w), np.uint8)
    sel = np.nonzero(regular)[0]
    X, Y, Rr = (np.ascontiguousarray(a[sel].astype(np.int32)) for a in (xs, ys, rr))
    lab.draw_discs(cover.ctypes.data, h, w, X.ctypes.data, Y.ctypes.data, Rr.ctypes.data, len(sel))
    inner = np.zeros((h, w), bool)
    inner[B:h - B, B:w - B] = True
    cover = cover.astype(bool) & inner
    regDiam = 2 * np.maximum(2, 0.8 * spacing) + 1
    rows = []
    for v in RULES:
        img = load(n, z, v)
        # A hole: a transparent pixel of the coverage in a transparent area that the cloud encloses (at
        # most 5000 px, not touching the border): a pixel freed beside the cloud or in a wide gap joins
        # the empty area around and is no hole
        empty = np.ascontiguousarray(img == 0).astype(np.uint8)
        tl = np.zeros((h, w), np.int32)
        tn = lab.label(empty.ctypes.data, h, w, 0, tl.ctypes.data)
        ta = np.bincount(tl.ravel(), minlength=tn + 1)
        enclosed = np.zeros(tn + 1, bool)
        enclosed[1:] = ta[1:] <= 5000
        enclosed[np.unique(np.concatenate([tl[0], tl[-1], tl[:, 0], tl[:, -1]]))] = False
        holes = int((cover & enclosed[tl]).sum())
        labels = np.zeros((h, w), np.int32)
        k = lab.label_eq(np.ascontiguousarray(img).ctypes.data, h, w, labels.ctypes.data)
        area = np.bincount(labels.ravel(), minlength=k + 1).astype(np.float64)
        cy = np.bincount(labels.ravel(), weights=np.repeat(np.arange(h), w).astype(np.float64), minlength=k + 1)
        cx = np.bincount(labels.ravel(), weights=np.tile(np.arange(w), h).astype(np.float64), minlength=k + 1)
        pts = np.bincount(labels.ravel(), weights=anchors.ravel().astype(np.float64), minlength=k + 1)
        # One disc, or the few discs of a small group, of one colour: a cloud whose colours repeat (a
        # ramp of heights) makes regions of many points, which are not blobs
        ids = np.nonzero((area[1:] >= 50) & (pts[1:] <= 3))[0] + 1
        diam = 2 * np.sqrt(area[ids] / math.pi)
        py, px = (cy[ids] / area[ids]).astype(int), (cx[ids] / area[ids]).astype(int)
        inside = inner[py, px]
        blob = inside & (diam > 2 * regDiam[py, px])
        r = res.get((n, z, v), {})
        rows.append(dict(cloud=n, z=z, v=v, blobs=int(blob.sum()), maxd=round(float(diam[blob].max())) if blob.any() else 0,
                         holes=holes, cover=int(cover.sum()), disagree=r.get("disagreePx", 0)))
    return rows


def main():
    res = {}
    for line in open(os.path.join(OUT, "results.jsonl")):
        r = json.loads(line)
        res[(r["cloud"], r["z"], str(r["variant"]))] = r
    keys = sorted({(c, z) for (c, z, v) in res if v == RULES[-1]})
    rows = []
    for c, z in keys:
        rows += analyse(c, z, res)
    json.dump(rows, open(os.path.join(OUT, "analysis.json"), "w"))


if __name__ == "__main__":
    main()
