import cadquery as cq

# Laird BMI-S-102, a one-piece board-level shield: 16.50 x 16.50 x 3.60 mm, 0.20 mm tin-plated steel
# (Laird sales drawing BMI-S-102-SALES). The drawing shows 20 vent holes in the top on a 5 x 5 grid with
# the middle left solid for the pick-up area; it does not dimension them, so their 1.8 mm diameter and
# 3.0 mm spacing are read off the drawing and approximate. The notched feet are drawn as plain walls.
# For footprint Laird_Technologies_BMI-S-102_16.50x16.50mm: origin at the can's centre, seated at z = 0.
L_X, L_Y, H = 16.50, 16.50, 3.60
T = 0.20
HOLE_D, HOLE_P = 1.8, 3.0

TIN = cq.Color(0.78, 0.78, 0.80)

can = (cq.Workplane("XY").rect(L_X, L_Y).extrude(H)
       .cut(cq.Workplane("XY").rect(L_X - 2 * T, L_Y - 2 * T).extrude(H - T)))
holes = [(ix * HOLE_P, iy * HOLE_P) for ix in range(-2, 3) for iy in range(-2, 3)
         if not (abs(ix) <= 1 and abs(iy) <= 1 and (ix, iy) not in ((-1, -1), (1, -1), (-1, 1), (1, 1)))]
assert len(holes) == 20
can = can.cut(cq.Workplane("XY").workplane(offset=H - T).pushPoints(holes).circle(HOLE_D / 2).extrude(T))

assy = cq.Assembly(name="BMI-S-102")
assy.add(can, name="can", color=TIN)
assy.export("Laird_Technologies_BMI-S-102_16.50x16.50mm.step")
