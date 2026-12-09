#!/usr/bin/env python3
"""Renders the modern point-cloud tiles of a COPC with ddb-tilers (DDBT_LIB: the libddbt.so to measure) over
the cloud's footprint (at most maxTilesPerSide tiles a side, around its centre), and the 512 px tiles of the
zoom below over the same pixels; saves the 256 px mosaic (RGBA) to $OUT/masks and prints one JSON line per
zoom with the pixels where the two disagree. Labels "-2" (anchors) and "spacing" are saved only.

usage: measure.py <copc> <name> <label> <zooms, comma separated> [maxTilesPerSide]
"""
import ctypes, io, json, math, os, sys
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("OUT", os.path.join(HERE, "out"))
lib = ctypes.CDLL(os.environ.get("DDBT_LIB", "/mnt/data/repos/ddb-tilers/build/linux-gcc-release/lib/libddbt.so"))
lab = ctypes.CDLL(os.path.join(OUT, "liblabel.so"))
lab.label.restype = ctypes.c_int32
lab.label.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32, ctypes.c_void_p]
lib.ddbtConfigure.argtypes = [ctypes.c_char_p]
lib.ddbtTileInfo.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.POINTER(ctypes.c_char_p)]
lib.ddbtMemoryTileFmt.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                  ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)), ctypes.POINTER(ctypes.c_int),
                                  ctypes.c_int, ctypes.c_bool, ctypes.c_bool, ctypes.c_char_p, ctypes.c_char_p]
lib.ddbtFree.argtypes = [ctypes.c_void_p]
lib.ddbtLastError.restype = ctypes.c_char_p

ORIGIN = 20037508.342789244


def label(mask, conn8):
    mask = np.ascontiguousarray(mask.astype(np.uint8))
    out = np.zeros(mask.shape, dtype=np.int32)
    n = lab.label(mask.ctypes.data, mask.shape[0], mask.shape[1], 1 if conn8 else 0, out.ctypes.data)
    return out, n


def tile(path, z, x, y, size):
    buf = ctypes.POINTER(ctypes.c_uint8)()
    n = ctypes.c_int(0)
    rc = lib.ddbtMemoryTileFmt(path.encode(), z, x, y, ctypes.byref(buf), ctypes.byref(n), size, True, True, None,
                               b"png")
    if rc != 0:
        raise RuntimeError(f"tile {z}/{x}/{y}: {rc} {lib.ddbtLastError()}")
    data = ctypes.string_at(buf, n.value)
    lib.ddbtFree(buf)
    return np.array(Image.open(io.BytesIO(data)).convert("RGBA"))


def tile_range(info, z, size_px, max_side):
    res = 2 * ORIGIN / (2 ** z)  # metres per 256-px tile at z (XYZ)
    x0 = int((info["minX"] + ORIGIN) // res); x1 = int((info["maxX"] + ORIGIN) // res)
    y0 = int((ORIGIN - info["maxY"]) // res); y1 = int((ORIGIN - info["minY"]) // res)
    if max_side and x1 - x0 + 1 > max_side:
        c = (x0 + x1) // 2; x0, x1 = c - max_side // 2, c - max_side // 2 + max_side - 1
    if max_side and y1 - y0 + 1 > max_side:
        c = (y0 + y1) // 2; y0, y1 = c - max_side // 2, c - max_side // 2 + max_side - 1
    return x0, x1, y0, y1


def mosaic(path, z, rng, size):
    x0, x1, y0, y1 = rng
    img = np.zeros(((y1 - y0 + 1) * size, (x1 - x0 + 1) * size, 4), dtype=np.uint8)
    for ty in range(y0, y1 + 1):
        for tx in range(x0, x1 + 1):
            img[(ty - y0) * size:(ty - y0 + 1) * size, (tx - x0) * size:(tx - x0 + 1) * size] = tile(path, z, tx, ty, size)
    return img


def metrics(img):
    opaque = img[:, :, 3] > 0
    labels, n = label(opaque, True)
    areas = np.bincount(labels.ravel(), minlength=n + 1)
    areas[0] = 0
    islands = [int(a) for a in areas[1:] if 200 <= a <= 20000]
    # Holes: transparent 4-connected areas enclosed by the cloud (not touching the border), of at most 5000 px
    tl, tn = label(~opaque, False)
    border = set(np.unique(np.concatenate([tl[0], tl[-1], tl[:, 0], tl[:, -1]])).tolist())
    tareas = np.bincount(tl.ravel(), minlength=tn + 1)
    holes = sum(int(tareas[i]) for i in range(1, tn + 1) if i not in border and tareas[i] <= 5000)
    return {"opaque": int(opaque.sum()), "blobs": len(islands), "blobPx": int(sum(islands)),
            "largestBlobDiam": round(2 * math.sqrt(max(islands) / math.pi), 1) if islands else 0, "holePx": holes}


def main():
    path, name, variant, zooms = sys.argv[1], sys.argv[2], sys.argv[3], [int(z) for z in sys.argv[4].split(",")]
    max_side = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    shots = os.environ.get("SHOTS")
    lib.ddbtConfigure(b'{"copcTilerMode": "modern", "copcTileCacheMb": 0, "threads": 28}')
    out = ctypes.c_char_p()
    if lib.ddbtTileInfo(path.encode(), 256, ctypes.byref(out)) != 0:
        raise RuntimeError(lib.ddbtLastError())
    info = json.loads(out.value)
    for z in zooms:
        rng = tile_range(info, z, 256, max_side)
        img = mosaic(path, z, rng, 256)
        np.savez_compressed(os.path.join(OUT, "masks", f"{name}-z{z}-v{variant}.npz"),
                            rgba=np.ascontiguousarray(img).view(np.uint32)[:, :, 0])
        if variant in ("-2", "spacing"):
            print(json.dumps({"cloud": name, "variant": variant, "z": z}), flush=True)
            continue
        m = metrics(img)
        # Agreement: the 512-px tiles of z - 1 over the same pixels
        x0, x1, y0, y1 = rng
        r512 = (x0 // 2, x1 // 2, y0 // 2, y1 // 2)
        big = mosaic(path, z - 1, r512, 512)
        oy, ox = (y0 - 2 * r512[2]) * 256, (x0 - 2 * r512[0]) * 256
        big = big[oy:oy + img.shape[0], ox:ox + img.shape[1]]
        m["disagreePx"] = int((np.any(big != img, axis=2)).sum())
        m.update({"cloud": name, "variant": variant, "z": z, "tiles": (x1 - x0 + 1) * (y1 - y0 + 1)})
        print(json.dumps(m), flush=True)
        if shots:
            Image.fromarray(img).save(os.path.join(OUT, "shots", f"{name}-z{z}-v{variant}.png"))


if __name__ == "__main__":
    main()
