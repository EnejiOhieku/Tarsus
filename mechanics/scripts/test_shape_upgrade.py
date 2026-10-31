import Part
print("ShapeUpgrade:", [m for m in dir(Part.ShapeUpgrade) if not m.startswith('_')])
print("ShapeFix:", [m for m in dir(Part.ShapeFix) if not m.startswith('_')])
