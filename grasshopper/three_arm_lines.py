# Grasshopper Python 3 component: three arms at 60°, 180°, 300°
# (The definition contains two identical copies of this component.)

import math
import Rhino.Geometry as rg

# Inputs:
# P: Point3d
# L: float

angles_deg = [60.0, 180.0, 300.0]

Lines = []
Ends = []

for a in angles_deg:
    t = math.radians(a)
    v = rg.Vector3d(math.cos(t), math.sin(t), 0.0)
    v.Unitize()
    v *= L

    end_pt = rg.Point3d(P.X + v.X, P.Y + v.Y, P.Z + v.Z)
    line = rg.Line(P, end_pt)

    Lines.append(line)
    Ends.append(end_pt)

# Outputs:
# Lines
# Ends
