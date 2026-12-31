import cadquery as cq

# Shenzhen Yiwei SMA.F.RA.TH.PCB (and its reverse-polarity twin SMA.M.RA.TH.PCB), SMA jack,
# right angle, through-hole: the generic "SMA-KWE" cube-body part. Sizes from the maker's
# drawing rev A, 2024-01-02: 14.5 overall, 13 from the top of the body to the leg tips, legs
# 3.5 long, barrel axis 10 above the leg tips (6.5 above the board), four 0.9 mm square legs
# 4.2 apart inside (5.1 between centers, flush with the body sides), 0.9 mm center pin,
# 1/4-36UNEF thread at 6.23 mm, 5 mm neck, 4.6 mm interface bore. Heights of the base, the
# groove and the cube, and the lengths of the nose, thread and neck, are scaled off the
# drawing (+/-0.15).
# Drawn in the frame of footprint SMA_Yiwei_SMA-RA-TH-PCB_Horizontal: origin on the center
# pin, seated on the board at z = 0, legs at (+/-2.55, +/-2.55), barrel along +Y (the
# footprint's -Y). Simplified: no thread form, plain socket contact.
BODY = 6.0                       # square, both the base and the cube
BASE_Z1, GROOVE_Z1, TOP = 3.0, 3.5, 9.5
GROOVE = 5.4                     # square section of the groove between base and cube
AXIS_Z = 6.5                     # barrel axis above the seating plane
NECK_D, NECK_Y1 = 5.0, 6.35      # from the cube face at y = 3.0
THREAD_D, THREAD_Y1 = 6.23, 10.45
NOSE_D, END_Y = 5.3, 11.45       # 14.5 overall less the 3.05 from the back face to the pin
BORE_D, BORE_DEPTH = 4.6, 4.3
PTFE_D = 4.1
LEG, PIN_D, BELOW = 0.9, 0.9, 3.5
P = 2.55

GOLD = cq.Color(0.85, 0.70, 0.28)
PTFE = cq.Color(0.95, 0.95, 0.93)

legs = cq.Workplane("XY")
for x, y in ((-P, -P), (P, -P), (-P, P), (P, P)):
    legs = legs.union(cq.Workplane("XY").workplane(offset=-BELOW).center(x, y)
                      .rect(LEG, LEG).extrude(BELOW + 0.5))
base = cq.Workplane("XY").rect(BODY, BODY).extrude(BASE_Z1)
groove = cq.Workplane("XY").workplane(offset=BASE_Z1).rect(GROOVE, GROOVE).extrude(GROOVE_Z1 - BASE_Z1)
cube = (cq.Workplane("XY").workplane(offset=GROOVE_Z1).rect(BODY, BODY).extrude(TOP - GROOVE_Z1)
        .edges("|Y").fillet(0.5))


def along_y(d, y0, y1):
    """A cylinder of diameter d on the barrel axis from y0 to y1."""
    return (cq.Workplane("XZ").workplane(offset=-y0).center(0, AXIS_Z).circle(d / 2)
            .extrude(-(y1 - y0)))


barrel = (along_y(NECK_D, BODY / 2 - 0.2, NECK_Y1)
          .union(along_y(THREAD_D, NECK_Y1, THREAD_Y1))
          .union(along_y(NOSE_D, THREAD_Y1, END_Y)))
body = legs.union(base).union(groove).union(cube).union(barrel)
# the interface bore from the nose, and the insulator's seat up from the board
body = body.cut(along_y(BORE_D, END_Y - BORE_DEPTH, END_Y + 0.1))
body = body.cut(cq.Workplane("XY").workplane(offset=-0.1).circle(PTFE_D / 2).extrude(AXIS_Z + 0.1))
body = body.cut(along_y(PTFE_D, 0, END_Y - BORE_DEPTH + 0.1))

# PTFE: a post up from the board to the axis, then along the barrel to the bottom of the bore
ptfe = (cq.Workplane("XY").circle(PTFE_D / 2).extrude(AXIS_Z)
        .union(cq.Workplane("XY").workplane(offset=AXIS_Z).sphere(PTFE_D / 2))
        .union(along_y(PTFE_D, 0, END_Y - BORE_DEPTH)))
# center conductor: the board pin up to the axis, then the socket contact along the barrel
pin_v = cq.Workplane("XY").workplane(offset=-BELOW).circle(PIN_D / 2).extrude(BELOW + AXIS_Z)
contact = along_y(1.27, 0, END_Y - 1.9)
ptfe = ptfe.cut(pin_v).cut(contact)
center = pin_v.union(contact.cut(along_y(0.95, END_Y - 4.5, END_Y)))

assy = cq.Assembly(name="SMA-RA-TH-PCB")
assy.add(body, name="body", color=GOLD)
assy.add(ptfe, name="insulator", color=PTFE)
assy.add(center, name="center_contact", color=GOLD)
assy.export("SMA_Yiwei_SMA-RA-TH-PCB_Horizontal.step")
