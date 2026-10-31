import Part
for name in ["hip_link","femur_link","tibia_link","mg90s_realistic","body_cover","chassis_body"]:
    p=f"tmp/scblobs/{name}.step"
    s=Part.Shape(); s.read(p)
    sol=s.Solids
    print(f"\n=== {name}: {len(sol)} solids, {len(s.Faces)} faces, volume {s.Volume:.0f}")
    for i,so in enumerate(sol):
        bb=so.BoundBox
        types={}
        for f in so.Faces: types[str(f.Surface.__class__.__name__)]=types.get(str(f.Surface.__class__.__name__),0)+1
        print(f"  [{i}] vol={so.Volume:9.1f} faces={len(so.Faces):5d} bbox=({bb.XMin:.1f},{bb.YMin:.1f},{bb.ZMin:.1f})..({bb.XMax:.1f},{bb.YMax:.1f},{bb.ZMax:.1f}) {types}")
