import Part
try:
    from OCC import *  # noqa
except Exception:
    pass
import FreeCAD  # noqa
for name in ["hip_link","femur_link","tibia_link"]:
    p=f"tmp/scblobs/{name}.step"
    s=Part.Shape(); s.read(p)
    sol=s.Solids
    main=max(sol,key=lambda x:x.Volume)
    print(f"\n{name}: main {len(main.Faces)} faces")
    u=main.removeSplitter()
    print(f"  removeSplitter -> {len(u.Faces)} faces")
    try:
        usd=Part.ShapeUpgrade_UnifySameDomain(main)
        usd.Build()
        r=usd.Shape()
        print(f"  UnifySameDomain -> {len(r.Faces)} faces")
    except Exception as e:
        print("  unify failed:", e)
