import sys, json
sys.path.insert(0, r"D:\NoGyro_CAD\src")
import build123d as bd
from stand import stand_assembly_at, CX, CY, CZ, FLOOR
import gimbal as G
OUT = r"C:\Users\smaga\AppData\Local\Temp\claude\s\761707378253\scratchpad\simmesh"
asm = stand_assembly_at(bd.Location())
info = {"ball": [CX, CY, CZ], "floor": FLOOR, "pivot_z": float(G.PIVOT_Z), "parts": {}}
for ch in asm.children:
    name = ch.label
    bd.export_stl(ch, f"{OUT}\\{name}.stl", tolerance=0.15, angular_tolerance=0.3)
    bb = ch.bounding_box()
    info["parts"][name] = {"volume_mm3": ch.volume, "bbox": [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]}
    print(name, round(ch.volume), [round(v, 1) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)])
json.dump(info, open(f"{OUT}\\info.json", "w"), indent=1)
