import cadquery as cq

# Leader Tech SMS-202-C, the snap-on cover of the SMS-202-F frame, per Leader Tech's SMS-202
# drawing (rev D): 17.07 x 17.07 x 2.01 mm, 0.20 mm (.008") pre-tin steel, 20 vent holes of
# 1.50 mm on a 3.14 mm grid starting 2.26 mm in from the edges (the drawing's pattern: full outer
# rows, the middle rows open only toward the sides). The skirt's snap slots are not drawn.
# Placed in the frame footprint's coordinates as fitted: the drawing gives 3.81 mm over the board
# for the assembly, so the cover spans z = 1.80 to 3.81. Attach it to the frame footprint as a
# second model.
L_X, L_Y, SKIRT = 17.07, 17.07, 2.01
T = 0.20
TOP = 3.81
Z0 = TOP - SKIRT
HOLE_D, PITCH, FIRST = 1.50, 3.14, 2.26
ROWS = ["XXXXX", "XX.XX", "X...X", "XX.XX", "XXXXX"]

TIN = cq.Color(0.78, 0.78, 0.80)

cover = (cq.Workplane("XY").workplane(offset=Z0).rect(L_X, L_Y).extrude(SKIRT)
         .cut(cq.Workplane("XY").workplane(offset=Z0).rect(L_X - 2 * T, L_Y - 2 * T)
              .extrude(SKIRT - T)))
pts = [(-L_X / 2 + FIRST + i * PITCH, L_Y / 2 - FIRST - j * PITCH)
       for j, row in enumerate(ROWS) for i, c in enumerate(row) if c == "X"]
holes = (cq.Workplane("XY").workplane(offset=TOP - T - 0.05).pushPoints(pts)
         .circle(HOLE_D / 2).extrude(T + 0.1))
cover = cover.cut(holes)

assy = cq.Assembly(name="SMS-202-C")
assy.add(cover, name="cover", color=TIN)
assy.export("LeaderTech_SMS-202-C_17.07x17.07mm.step")
