import cadquery as cq

# XR (Dongguan Xiangru) XRIM404020S2R2MGCA molded power inductor (metal-powder
# core), from the XR datasheet's Outline Dimensions: body 4.1 x 4.1 (+/-0.2),
# 2.0 max tall; two bottom terminals 1.4 (+/-0.2) deep across the full 4.1 width
# with a 1.3 (+/-0.2) gap between them, so they run out to the body ends. Drawn
# at nominal size (height at its 2.0 maximum) in the footprint frame of
# IND_XRIM404020S2R2MGCA: origin at the body centre, pad 1 on -X, seated on the
# board at z = 0.
BODY, H = 4.1, 2.0          # body side and overall height
CORNER_R = 0.15             # slightly rounded body corners in the top view
TERM_D, TERM_L = 1.4, 4.1   # terminal depth (X) and length (Y)
GAP = 1.3                   # between the terminals' inner edges
TERM_T = 0.08               # terminal plating, proud of the body bottom
SEAT = 0.04                 # body bottom; the terminals overlap it, no shared faces

GREY = cq.Color(0.20, 0.20, 0.22)
TIN = cq.Color(0.75, 0.76, 0.78)

body = (cq.Workplane("XY").workplane(offset=SEAT)
        .rect(BODY, BODY).extrude(H - SEAT)
        .edges("|Z").fillet(CORNER_R))

x0 = GAP / 2 + TERM_D / 2
terms = [cq.Workplane("XY").center(sx * x0, 0).rect(TERM_D, TERM_L).extrude(TERM_T)
         for sx in (-1, 1)]

assy = cq.Assembly(name="IND_XRIM404020S2R2MGCA")
assy.add(body, name="body", color=GREY)
for i, t in enumerate(terms):
    assy.add(t, name=f"terminal{i + 1}", color=TIN)
assy.export("IND_XRIM404020S2R2MGCA.step")
