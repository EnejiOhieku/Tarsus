import Part, sys, os
for name in ["hip_link","femur_link","tibia_link"]:
    p=f"exports/step/{name}.step"
    s=Part.Shape(); s.read(p)
    sol = s.Solids
    print(f"\n=== {name}: {len(sol)} solids, {len(s.Faces)} faces total")
    for i,so in enumerate(sol):
        bb=so.BoundBox
        print(f"  solid[{i}] vol={so.Volume:9.1f} faces={len(so.Faces)} bbox=({bb.XMin:.1f},{bb.YMin:.1f},{bb.ZMin:.1f})..({bb.XMax:.1f},{bb.YMax:.1f},{bb.ZMax:.1f})")
