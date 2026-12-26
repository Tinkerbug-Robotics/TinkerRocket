import cadquery as cq

# Abracon AFII-SW-0074-Q GNSS L5 SAW filter, data sheet revised 07-01-25, "Product
# Dimensions": body 1.40 x 1.10 (+/-0.05), 0.60 (+/-0.05) tall on a base 0.20 max thick,
# five 0.25 x 0.325 terminals. Pin 1 (input) sits alone on the body's centre row, 0.5 left
# of the middle column; pins 2/5 and 3/4 form the two right-hand columns at +/-0.2875.
# The terminals are where the RF360 1411 package has them.
# Drawn in the frame of footprint FIL_SAW-5_1.4x1.1mm_Abracon (origin at the body centre,
# seated at z = 0). KiCad model +Y is footprint -Y: the top view puts pins 5 and 4 on the
# upper row, so they are at y = +0.2875 here.
L, W, H = 1.4, 1.1, 0.6
PAD_X, PAD_Y, PAD_T = 0.25, 0.325, 0.02
SUBSTRATE_T = 0.18
PADS = {1: (-0.5, 0.0), 2: (0.0, -0.2875), 3: (0.5, -0.2875),
        4: (0.5, 0.2875), 5: (0.0, 0.2875)}

LID = cq.Color(0.13, 0.13, 0.14)
SUBSTRATE = cq.Color(0.75, 0.75, 0.74)
GOLD = cq.Color(0.85, 0.70, 0.30)
MARK = cq.Color(0.75, 0.75, 0.75)

substrate = (cq.Workplane("XY").workplane(offset=PAD_T)
             .rect(L, W).extrude(SUBSTRATE_T))
lid = (cq.Workplane("XY").workplane(offset=PAD_T + SUBSTRATE_T)
       .rect(L, W).extrude(H - PAD_T - SUBSTRATE_T))
# Pin 1 marking: the top view's dot sits over pin 1, on the centre row.
dot = (cq.Workplane("XY").workplane(offset=H)
       .center(-0.5, 0.0).circle(0.07).extrude(0.005))

assy = cq.Assembly(name="AFII-SW-0074-Q")
assy.add(substrate, name="substrate", color=SUBSTRATE)
assy.add(lid, name="lid", color=LID)
assy.add(dot, name="pin1_mark", color=MARK)
for n, (x, y) in PADS.items():
    pad = cq.Workplane("XY").center(x, y).rect(PAD_X, PAD_Y).extrude(PAD_T)
    assy.add(pad, name=f"pad{n}", color=GOLD)
assy.export("FIL_SAW-5_1.4x1.1mm_Abracon.step")
