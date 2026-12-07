import cadquery as cq

# Leader Tech SMS-202-F, the frame of a two-piece board-level shield, per Leader Tech's SMS-202
# drawing (rev D): 16.51 x 16.51 x 3.60 mm, 0.20 mm (.008") pre-tin steel. The top is a 0.99 mm
# lip (measured from the outside face) round a window crossed by the pick-up bridge: four 0.97 mm
# arms on the centerlines meeting a 5.99 mm disc. The walls' relief notches are not drawn.
# Its cover, SMS-202-C, is the separate model LeaderTech_SMS-202-C_17.07x17.07mm.step.
# Frame of footprint LeaderTech_SMS-202-F_16.51x16.51mm: origin at the frame centre, seated at
# z = 0; the walls sit on the footprint's pad ring.
L_X, L_Y, H = 16.51, 16.51, 3.60
T = 0.20
LIP = 0.99            # outside face to the window edge
ARM_W = 0.97
DISC_D = 5.99

TIN = cq.Color(0.78, 0.78, 0.80)

walls = (cq.Workplane("XY").rect(L_X, L_Y).extrude(H)
         .cut(cq.Workplane("XY").rect(L_X - 2 * T, L_Y - 2 * T).extrude(H)))
top = (cq.Workplane("XY").workplane(offset=H - T).rect(L_X - 2 * T, L_Y - 2 * T).extrude(T)
       .cut(cq.Workplane("XY").workplane(offset=H - T)
            .rect(L_X - 2 * LIP, L_Y - 2 * LIP).extrude(T)))
bridge = (cq.Workplane("XY").workplane(offset=H - T).rect(L_X - 2 * LIP, ARM_W).extrude(T)
          .union(cq.Workplane("XY").workplane(offset=H - T).rect(ARM_W, L_Y - 2 * LIP).extrude(T))
          .union(cq.Workplane("XY").workplane(offset=H - T).circle(DISC_D / 2).extrude(T)))

assy = cq.Assembly(name="SMS-202-F")
assy.add(walls.union(top).union(bridge), name="frame", color=TIN)
assy.export("LeaderTech_SMS-202-F_16.51x16.51mm.step")
