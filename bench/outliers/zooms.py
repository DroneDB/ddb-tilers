"""The zooms a cloud is measured at: the one the map opens on it at (fitted in 1000 px), the next for a
large cloud, and 18 to 20, up to its maximum zoom."""
import ctypes, json, math, sys, os
lib = ctypes.CDLL(os.environ.get("DDBT_LIB"))
lib.ddbtTileInfo.argtypes=[ctypes.c_char_p, ctypes.c_int, ctypes.POINTER(ctypes.c_char_p)]
lib.ddbtConfigure(b'{"copcTilerMode":"modern"}')
out=ctypes.c_char_p()
if lib.ddbtTileInfo(sys.argv[1].encode(),256,ctypes.byref(out)): sys.exit(1)
i=json.loads(out.value); side=max(i['maxX']-i['minX'], i['maxY']-i['minY'])
o=int(math.floor(math.log2(2*math.pi*6378137/256/(side/1000))))
zs=sorted({o, 18, 19, 20} | ({o+1} if o < 17 else set()))
print(",".join(str(z) for z in zs if z <= int(i['maxZoom'])))
