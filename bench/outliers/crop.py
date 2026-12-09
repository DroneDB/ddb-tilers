"""Crops of the tiles around a global pixel (gx, gy) at zoom z, drawn by a library: crop.py <copc> <z> <gx> <gy> <out.png> [half]"""
import ctypes, io, os, sys
import numpy as np
from PIL import Image
lib = ctypes.CDLL(os.environ["DDBT_LIB"])
lib.ddbtConfigure(b'{"copcTilerMode": "modern", "copcTileCacheMb": 0}')
lib.ddbtMemoryTileFmt.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8)), ctypes.POINTER(ctypes.c_int), ctypes.c_int, ctypes.c_bool, ctypes.c_bool, ctypes.c_char_p, ctypes.c_char_p]
lib.ddbtFree.argtypes = [ctypes.c_void_p]
path, z, gx, gy, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
half = int(sys.argv[6]) if len(sys.argv) > 6 else 150
tx0, ty0 = (gx - half) // 256, (gy - half) // 256
tx1, ty1 = (gx + half) // 256, (gy + half) // 256
img = np.zeros(((ty1 - ty0 + 1) * 256, (tx1 - tx0 + 1) * 256, 4), np.uint8)
for ty in range(ty0, ty1 + 1):
    for tx in range(tx0, tx1 + 1):
        buf = ctypes.POINTER(ctypes.c_uint8)(); n = ctypes.c_int()
        if lib.ddbtMemoryTileFmt(path.encode(), z, tx, ty, ctypes.byref(buf), ctypes.byref(n), 256, True, True, None, b"png") == 0:
            img[(ty - ty0) * 256:(ty - ty0 + 1) * 256, (tx - tx0) * 256:(tx - tx0 + 1) * 256] = np.array(Image.open(io.BytesIO(ctypes.string_at(buf, n.value))).convert("RGBA"))
            lib.ddbtFree(buf)
ox, oy = gx - half - tx0 * 256, gy - half - ty0 * 256
crop = img[oy:oy + 2 * half, ox:ox + 2 * half]
bg = Image.new("RGBA", (2 * half, 2 * half), (40, 40, 40, 255))
bg.alpha_composite(Image.fromarray(crop))
bg.convert("RGB").save(out)
