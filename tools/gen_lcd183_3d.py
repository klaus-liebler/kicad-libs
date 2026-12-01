"""Display P&O P183B001-V4-CTP (1.83in, 240x284, ST7789P3 + touch, 18-pin FPC 0.5 mm) for liebler_OPTO.

Generates (next to the library, run with the Python that has cadquery: `py tools/gen_lcd183_3d.py`):
  liebler_OPTO.pretty/Display_P183B001-V4-CTP_bent.step   display + FPC bent back under the display (coloured)
  liebler_OPTO.pretty/Display_P183B001-V4-CTP.kicad_mod   footprint = FPC connector JUSHUO AFC01-S18FCA-00
                                                           + display outlines (User.Drawings, F.Fab) + both 3D models

Convention as Display_P169H002-CTP: footprint origin = connector origin, pads = connector land pattern,
display model attached with offset 0 (model already in footprint coordinates).

Pad numbers = DISPLAY FPC pins (not connector circuits): with the FPC bent back under the display its contacts face
down and display pin 1 lies at +x (right, top view), while connector circuit 1 is at -x. So pad n sits at
x = +4.25 - (n-1)*0.5; a schematic pin n = display pin n then lands correctly.

Data (datasheet lcd_P183B001-V4-CTP.pdf, rev A 2025-10-18, p.9 outline drawing):
  cover glass (CG) 37.34 x 44.43 x 1.80, R8; LCM/backlight 31.72 x 39.23 x 1.89; touch sensor 31.32 x 38.14;
  viewing area 29.92 x 35.33 (3.62 from CG top, 3.71 left/right); active area 29.52 x 34.93; total 4.0;
  FPC + PI stiffener 0.30, contact field 9.5 x 3.3, 18 x 0.5; bent: contact tip 24.52 above the CG bottom
  edge, bend 1.0-1.2 inside the CG edge.
Connector (afc01-s18fca datasheet, "0.5mm pitch flip, bottom contact, H2.0"): land pattern as in the
  EasyEDA import (pads y=-1.34, 0.3x1.5; holding pads +-5.95/+1.34, 2.0x1.6), front edge y=+4.375,
  FPC insertion depth 3.53 -> FPC tip at y=+0.845.
Display underside 2.5 mm above the PCB (parts below max. 2.3 mm).
"""
import math
import os
import uuid

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, "..", "liebler_OPTO.pretty")
NAME = "Display_P183B001-V4-CTP"
STEP = NAME + "_bent.step"
CONN_WRL = "AFC01-S18FCA-00.wrl"

# ---------------------------------------------------------------- geometry (footprint coordinates, mm, y down)
TIP_Y = 4.375 - 3.53
CG_W, CG_H, CG_T, CG_R = 37.34, 44.43, 1.80, 8.0
CG_BOT = TIP_Y + 24.52
CG_TOP = CG_BOT - CG_H
CG_CY = (CG_TOP + CG_BOT) / 2
LCM_W, LCM_H, LCM_T = 31.72, 39.23, 1.89
SEN_W, SEN_H = 31.32, 38.14
VA_W, VA_H, VA_TOP, VA_R = 29.92, 35.33, 3.62, 5.0
Z_LCM = 2.5
Z_TOP = Z_LCM + 4.0
Z_CG = Z_TOP - CG_T
FPC_T, FPC_W = 0.12, 9.5
STIFF_T = 0.30 - FPC_T
CONT_L, PITCH, N = 3.3, 0.5, 18
Z_LOW = 0.60
Z_UP = Z_LCM + 0.5
LCM_BOT = CG_CY + LCM_H / 2
BEND_OUT = CG_BOT - 1.0
RC = (Z_UP - Z_LOW) / 2
BEND_CY = BEND_OUT - RC - FPC_T / 2
BEND_CZ = (Z_UP + Z_LOW) / 2 + FPC_T / 2


def Y(y):
    return -y


def box(x0, x1, y0, y1, z0, z1, fillet=0.0):
    b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, Y((y0 + y1) / 2), (z0 + z1) / 2))
    return b.edges("|Z").fillet(fillet) if fillet > 0 else b


def make_step(path):
    cg = box(-CG_W / 2, CG_W / 2, CG_TOP, CG_BOT, Z_CG, Z_TOP, CG_R)
    sensor = box(-SEN_W / 2, SEN_W / 2, CG_CY - SEN_H / 2, CG_CY + SEN_H / 2, Z_LCM + LCM_T, Z_CG, 2.0)
    lcm = box(-LCM_W / 2, LCM_W / 2, CG_CY - LCM_H / 2, LCM_BOT, Z_LCM, Z_LCM + LCM_T, 1.0)
    va = box(-VA_W / 2, VA_W / 2, CG_TOP + VA_TOP, CG_TOP + VA_TOP + VA_H, Z_TOP, Z_TOP + 0.02, VA_R)
    x0, x1 = -FPC_W / 2, FPC_W / 2
    upper = box(x0, x1, LCM_BOT - 2.0, BEND_CY, Z_UP, Z_UP + FPC_T)
    ring = (cq.Workplane("YZ").circle(RC + FPC_T / 2).circle(RC - FPC_T / 2).extrude(FPC_W)
            .translate((x0, Y(BEND_CY), BEND_CZ)))
    half = cq.Workplane("XY").box(FPC_W + 2, RC * 2 + 2, RC * 2 + 2).translate((0, Y(BEND_CY) - (RC + 1), BEND_CZ))
    fpc = upper.union(ring.intersect(half)).union(box(x0, x1, TIP_Y, BEND_CY, Z_LOW, Z_LOW + FPC_T))
    stiff = box(x0, x1, TIP_Y, TIP_Y + CONT_L, Z_LOW + FPC_T, Z_LOW + FPC_T + STIFF_T)
    contacts = None
    for i in range(N):
        cx = (N - 1) / 2 * PITCH - i * PITCH           # display pin 1 at +x
        c = box(cx - 0.15, cx + 0.15, TIP_Y, TIP_Y + CONT_L, Z_LOW - 0.02, Z_LOW)
        contacts = c if contacts is None else contacts.union(c)
    asm = cq.Assembly(name=NAME + "_bent")
    asm.add(cg, name="cover_glass", color=cq.Color(0.05, 0.05, 0.06, 1))
    asm.add(sensor, name="touch_sensor", color=cq.Color(0.15, 0.15, 0.15, 1))
    asm.add(lcm, name="lcm", color=cq.Color(0.75, 0.75, 0.78, 1))
    asm.add(va, name="viewing_area", color=cq.Color(0.05, 0.08, 0.35, 1))
    asm.add(fpc, name="fpc", color=cq.Color(0.85, 0.55, 0.10, 1))
    asm.add(stiff, name="stiffener", color=cq.Color(0.70, 0.45, 0.10, 1))
    asm.add(contacts, name="contacts", color=cq.Color(0.95, 0.80, 0.25, 1))
    asm.export(path) if hasattr(asm, "export") else asm.save(path)


# ---------------------------------------------------------------- footprint text
def U():
    return str(uuid.uuid4())


def stroke(w, t="solid"):
    return '(stroke (width %.3f) (type %s))' % (w, t)


def line(x0, y0, x1, y1, layer, w=0.1, t="solid"):
    return '\t(fp_line (start %.4f %.4f) (end %.4f %.4f) %s (layer "%s") (uuid "%s"))\n' % (x0, y0, x1, y1, stroke(w, t), layer, U())


def arc(sx, sy, mx, my, ex, ey, layer, w=0.1, t="solid"):
    return '\t(fp_arc (start %.4f %.4f) (mid %.4f %.4f) (end %.4f %.4f) %s (layer "%s") (uuid "%s"))\n' % (
        sx, sy, mx, my, ex, ey, stroke(w, t), layer, U())


def rrect(cx, cy, w, h, r, layer, wd=0.1, t="solid"):
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    s = (line(x0 + r, y0, x1 - r, y0, layer, wd, t) + line(x1, y0 + r, x1, y1 - r, layer, wd, t) +
         line(x1 - r, y1, x0 + r, y1, layer, wd, t) + line(x0, y1 - r, x0, y0 + r, layer, wd, t))
    if r > 0:
        k = r * (1 - math.sqrt(0.5))
        s += arc(x1 - r, y0, x1 - k, y0 + k, x1, y0 + r, layer, wd, t)
        s += arc(x1, y1 - r, x1 - k, y1 - k, x1 - r, y1, layer, wd, t)
        s += arc(x0 + r, y1, x0 + k, y1 - k, x0, y1 - r, layer, wd, t)
        s += arc(x0, y0 + r, x0 + k, y0 + k, x0 + r, y0, layer, wd, t)
    return s


def text(s, x, y, layer, size=1.0, rot=0):
    return ('\t(fp_text user "%s" (at %.3f %.3f %d) (layer "%s") (uuid "%s")\n\t\t(effects (font (size %.2f %.2f) (thickness %.3f)) (justify left)))\n'
            % (s, x, y, rot, layer, U(), size, size, size * 0.15))


def prop(name, value, x, y, layer, hide=True):
    return ('\t(property "%s" "%s" (at %.2f %.2f 0) (layer "%s")%s (uuid "%s")\n\t\t(effects (font (size 1 1) (thickness 0.15))))\n'
            % (name, value, x, y, layer, " (hide yes)" if hide else "", U()))


def make_fp(path):
    D, FAB = "Dwgs.User", "F.Fab"   # canonical name of User.Drawings
    s = '(footprint "%s"\n\t(version 20241229)\n\t(generator "gen_lcd183_3d")\n\t(layer "F.Cu")\n' % NAME
    s += ('\t(descr "P&O P183B001-V4-CTP 1.83in 240x284 IPS (ST7789P3) + CTP, FPC bent back under the display into '
          'JUSHUO AFC01-S18FCA-00 (0.5 mm, bottom contact, H2.0, LCSC C262666). Pads numbered as DISPLAY pins. '
          'Display underside 2.5 mm above PCB.")\n')
    s += '\t(tags "display LCD 1.83 ST7789P3 touch FPC 18pin 0.5mm")\n'
    s += prop("Reference", "X1", 0, -3.2, "F.Fab", hide=False)
    s += prop("Value", NAME, 0, 6.0, "F.Fab")
    s += prop("Datasheet", "", 0, 0, "F.Fab")
    s += prop("Description", "", 0, 0, "F.Fab")
    s += prop("LCSC", "C262666", 0, 0, "F.Fab")
    s += '\t(attr smd)\n'
    # connector: fab body, silk outline (clear of the pads), courtyard (connector only - parts under the display allowed)
    s += rrect(0, (-1.0 + 4.375) / 2, 13.4, 5.375, 0, FAB)
    s += line(-6.7, -0.3, -6.7, 0.35, "F.SilkS", 0.12) + line(6.7, -0.3, 6.7, 0.35, "F.SilkS", 0.12)
    s += line(-4.9, 4.375, 4.9, 4.375, "F.SilkS", 0.12)
    s += '\t(fp_circle (center 4.25 -2.55) (end 4.45 -2.55) %s (fill yes) (layer "F.SilkS") (uuid "%s"))\n' % (stroke(0.12), U())
    s += rrect(0, (-2.34 + 4.65) / 2, 14.4, 6.99, 0, "F.CrtYd", 0.05)
    # display outlines
    for layer in (D, FAB):
        s += rrect(0, CG_CY, CG_W, CG_H, CG_R, layer, 0.1)
    s += rrect(0, CG_CY, LCM_W, LCM_H, 1.0, D, 0.1, "dash")
    s += rrect(0, CG_TOP + VA_TOP + VA_H / 2, VA_W, VA_H, VA_R, D, 0.1, "dot")
    # FPC under the display (dashed) + contact field + connector centre
    s += rrect(0, (TIP_Y + BEND_OUT) / 2, FPC_W, BEND_OUT - TIP_Y, 0, D, 0.1, "dash")
    s += rrect(0, TIP_Y + CONT_L / 2, FPC_W, CONT_L, 0, D, 0.15)
    s += line(-1.0, 0, 1.0, 0, D, 0.1) + line(0, -1.0, 0, 1.0, D, 0.1)
    s += text("Buchse AFC01-S18FCA (Ursprung), FPC-Spitze y=+%.2f" % TIP_Y, 1.2, -0.6, D, 0.8)
    s += text("Kontaktfeld 9,5 x 3,3 (Kontakte unten, Display-Pin 1 rechts)", 5.2, TIP_Y + CONT_L / 2, D, 0.8)
    s += text("FPC-Biegung, 1 mm innerhalb Deckglas", -FPC_W / 2, BEND_OUT + 0.4, D, 0.8)
    s += text("LCD 1.83in P183B001, Unterkante 2,5 mm ueber PCB, darunter max. 2,3 mm Bauhoehe", -CG_W / 2 + 1, CG_TOP + 1.8, D, 1.0)
    s += text("Viewing Area 29,92 x 35,33", -VA_W / 2 + 1, CG_TOP + VA_TOP + 1.5, D, 0.8)
    # pads: number = display FPC pin (pin 1 at +x), holding pads as in the connector land pattern
    for n in range(1, N + 1):
        x = 4.25 - (n - 1) * PITCH
        s += '\t(pad "%d" smd rect (at %.3f -1.34) (size 0.3 1.5) (layers "F.Cu" "F.Paste" "F.Mask") (uuid "%s"))\n' % (n, x, U())
    s += '\t(pad "19" smd rect (at 5.95 1.34 180) (size 2 1.6) (layers "F.Cu" "F.Paste" "F.Mask") (uuid "%s"))\n' % U()
    s += '\t(pad "20" smd rect (at -5.95 1.34) (size 2 1.6) (layers "F.Cu" "F.Paste" "F.Mask") (uuid "%s"))\n' % U()
    s += '\t(embedded_fonts no)\n'
    for m in (CONN_WRL, STEP):
        s += '\t(model "${CUSTOM_LIBS}/liebler_OPTO.pretty/%s"\n\t\t(offset (xyz 0 0 0))\n\t\t(scale (xyz 1 1 1))\n\t\t(rotate (xyz 0 0 0))\n\t)\n' % m
    s += ')\n'
    open(path, "w", newline="\n").write(s)


if __name__ == "__main__":
    make_step(os.path.join(LIB, STEP))
    make_fp(os.path.join(LIB, NAME + ".kicad_mod"))
    print("CG y %.2f..%.2f x +-%.2f, tip y %.3f, bend r %.2f (axis y %.2f)" % (CG_TOP, CG_BOT, CG_W / 2, TIP_Y, RC, BEND_CY))
