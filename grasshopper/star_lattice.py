# Grasshopper Python 3 component: auxetic star-lattice generator
# Inputs: C (centre point), m (side length), angle (apex angle, deg), R (rings), rot (rotation, deg)
# Outputs: G (green points), B (blue points), T (outer apexes), Tris (unique triangle polylines)

import Rhino
import math

# =================================================
# Tolerance used for de-duplication (mm)
# 0.01 mm recommended (the Rhino document tolerance also works)
# =================================================
try:
    import scriptcontext as sc
    DOC_TOL = sc.doc.ModelAbsoluteTolerance
except:
    DOC_TOL = 0.01

TOL = DOC_TOL if DOC_TOL and DOC_TOL > 0 else 0.01

# -------------------------------------------------
# Point -> quantized key (guards against floating-point error)
# -------------------------------------------------
def pt_key(p, tol=TOL):
    return (int(round(p.X / tol)),
            int(round(p.Y / tol)),
            int(round(p.Z / tol)))

# -------------------------------------------------
# Triangle -> unique key (independent of vertex order)
# -------------------------------------------------
def tri_key(p1, p2, p3, tol=TOL):
    k1 = pt_key(p1, tol)
    k2 = pt_key(p2, tol)
    k3 = pt_key(p3, tol)
    return tuple(sorted([k1, k2, k3]))

# -------------------------------------------------
# With p1->p2 as the base, return the two candidate apexes of an equilateral triangle
# -------------------------------------------------
def equilateral_candidates(p1, p2):
    x1, y1, z1 = p1.X, p1.Y, p1.Z
    x2, y2, z2 = p2.X, p2.Y, p2.Z

    dx = x2 - x1
    dy = y2 - y1
    dz = z2 - z1

    r = math.sqrt(3.0) / 2.0   # √3 / 2

    # +60°
    x3a = x1 + 0.5 * dx - r * dy
    y3a = y1 + r * dx    + 0.5 * dy

    # -60°
    x3b = x1 + 0.5 * dx + r * dy
    y3b = y1 - r * dx    + 0.5 * dy

    # Z: use the midpoint
    z3 = z1 + 0.5 * dz

    return (Rhino.Geometry.Point3d(x3a, y3a, z3),
            Rhino.Geometry.Point3d(x3b, y3b, z3))

# -------------------------------------------------
# Build one local six-point star unit
# Inputs: centre C, side length m, apex angle angle_rad (radians), local rotation rot_deg (degrees)
# Outputs: G, B, T, Tris for this unit (Tris is already de-duplicated here)
# -------------------------------------------------
def make_star(C, m, angle_rad, rot_deg, tri_seen, tol=TOL):
    G = []
    B = []
    T = []
    Tris = []

    # === Isosceles triangle: both legs = m, apex angle = angle ===
    half = angle_rad * 0.5
    sin_h = math.sin(half)
    cos_h = math.cos(half)

    n = 2.0 * m * sin_h           # blue-to-blue distance

    # Blue-point radius: three points 120° apart, chord n = R_b * √3
    R_b = n / math.sqrt(3.0)

    # Green-point radius: from the law of cosines
    R_g = (m * (math.sqrt(3.0) * sin_h + 3.0 * cos_h)) / 3.0

    cx, cy, cz = C.X, C.Y, C.Z
    rot_rad = math.radians(rot_deg)

    # --- Generate 3 green points + 3 blue points ---
    for i in range(3):
        theta_g = rot_rad + 2.0 * math.pi * i / 3.0
        gx = cx + R_g * math.cos(theta_g)
        gy = cy + R_g * math.sin(theta_g)
        g = Rhino.Geometry.Point3d(gx, gy, cz)
        G.append(g)

        theta_b = theta_g + math.pi / 3.0
        bx = cx + R_b * math.cos(theta_b)
        by = cy + R_b * math.sin(theta_b)
        b = Rhino.Geometry.Point3d(bx, by, cz)
        B.append(b)

    # --- Build outward equilateral triangles on each G-B edge (de-duplicated) ---
    for i in range(3):
        g = G[i]
        b_prev = B[(i - 1) % 3]
        b_curr = B[i]

        for p1, p2 in [(g, b_prev), (g, b_curr)]:
            t1, t2 = equilateral_candidates(p1, p2)

            # Pick the apex farther from the centre so the triangle grows outward
            d1 = t1.DistanceTo(C)
            d2 = t2.DistanceTo(C)
            t = t1 if d1 > d2 else t2

            # ====== De-duplicate using the triangle key ======
            k = tri_key(p1, p2, t, tol)
            if k in tri_seen:
                continue
            tri_seen.add(k)

            T.append(t)
            poly = Rhino.Geometry.Polyline([p1, p2, t, p1])
            Tris.append(poly)

    return G, B, T, Tris

# ======================= Main =======================

G = []      # all green points
B = []      # all blue points
T = []      # all outer apexes
Tris = []   # all unique triangle polylines

# Set used for de-duplication
tri_seen = set()

if (C is None) or (m is None) or (angle is None) or (R is None):
    pass
else:
    m = float(m)
    angle_deg = float(angle)
    angle_rad = math.radians(angle_deg)
    rings = int(R)
    rot_deg = float(rot) if rot is not None else 0.0

    # Recompute n and R_b to get the centre-to-centre spacing L
    half = angle_rad * 0.5
    sin_h = math.sin(half)
    cos_h = math.cos(half)

    n = 2.0 * m * sin_h
    R_b = n / math.sqrt(3.0)

    # === Centre-to-centre distance L (current formula) ===
    L = math.sqrt(3.0) * n / 6.0 + m * cos_h + R_b

    if abs(L) < 1e-9:
        pass
    else:
        sqrt3 = math.sqrt(3.0)

        # Triangular-lattice basis vectors (length = L, 60° apart)
        e1x, e1y = L, 0.0
        e2x, e2y = 0.5 * L, 0.5 * sqrt3 * L

        origin = C

        # Copy the unit onto each (i, j) lattice site
        for i in range(-rings, rings + 1):
            for j in range(-rings, rings + 1):

                ring = max(abs(i), abs(j), abs(i + j))
                if ring > rings:
                    continue

                # Keep only:
                #  - every even ring
                #  - and, if R is odd, the outermost ring R as well
                keep = (ring % 2 == 0) or ((rings % 2 == 1) and (ring == rings))
                if not keep:
                    continue

                vx = e1x * i + e2x * j
                vy = e1y * i + e2y * j

                center_ij = Rhino.Geometry.Point3d(
                    origin.X + vx,
                    origin.Y + vy,
                    origin.Z
                )

                Gi, Bi, Ti, Trisi = make_star(center_ij, m, angle_rad, rot_deg, tri_seen, TOL)

                G.extend(Gi)
                B.extend(Bi)
                T.extend(Ti)
                Tris.extend(Trisi)

# Outputs: G, B, T, Tris
