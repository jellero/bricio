# ---------------------------------------------------------------- STS3215 placement helpers
from OCP.gp import gp_Trsf
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def frame_loc(c, ex, ey, ez):
    t = gp_Trsf(); t.SetValues(ex[0], ey[0], ez[0], c[0], ex[1], ey[1], ez[1], c[1], ex[2], ey[2], ez[2], c[2])
    return Loc(t)
st = P['st']
ST_T, ST_W, ST_A, ST_F, HORN_F = st['T'], st['W'] / 2, st['ax'], st['far'], st['horn_t']
def st_parts(c, et, el):
    """STS3215: output axis et through c (body mid-plane), far end of the body towards el.
    Returns (body, front horn, rear idler horn); both horns turn with the output and carry 4 screw holes at r 7."""
    ew = cross(et, el); L = frame_loc(c, el, ew, et)
    b = box(-ST_A, ST_F, -ST_W, ST_W, -ST_T, ST_T)
    b = b.union(box(st['conn'][0], st['conn'][1], -st['conn'][2], st['conn'][2], -st['conn'][3], -ST_T + 0.01))   # 2 bus connectors on the rear face
    hf = cylZ(st['horn_r'], ST_T + 0.3, HORN_F, 0, 0).union(cylZ(4.5, ST_T - 0.01, ST_T + 0.31, 0, 0))
    hb = cylZ(st['horn_r'], -HORN_F + 0.4, -ST_T + 0.01, 0, 0)
    for a in range(4):
        x, y = 7.0 * math.cos(math.radians(45 + 90 * a)), 7.0 * math.sin(math.radians(45 + 90 * a))
        hf = hf.cut(cylZ(1.25, 0, 30, x, y)); hb = hb.cut(cylZ(1.25, -30, 0, x, y))
    mv = lambda w: w.val().moved(L)
    return mv(b), mv(hf), mv(hb)
def horn_holes(c, axis, a0, a1):
    """4 horn screws (r 7, 45 deg) + centre hole through a fork leg; axis 'x' or 'y'."""
    hs = []
    for a in range(4):
        u, v = 7.0 * math.cos(math.radians(45 + 90 * a)), 7.0 * math.sin(math.radians(45 + 90 * a))
        hs.append(cylX(1.35, a0, a1, c[1] + u, c[2] + v) if axis == 'x' else cylY(1.35, a0, a1, c[0] + u, c[2] + v))
    hs.append(cylX(2.2, a0, a1, c[1], c[2]) if axis == 'x' else cylY(2.2, a0, a1, c[0], c[2]))
    return hs
X_SC = BE['w'] / 2 - 2.4 - ST_T               # shoulder STS3215 mid-plane |X|: front face 0.4 inside the 2 mm belly wall, horn just outside it

# ---------------------------------------------------------------- BELLY (sits on the core, above the tracks)
Z_SPK = 50.0 + DZ; Z_TOF = 73.0 + DZ
zb = Z_PAN_OUT - mg['top']; fl0 = zb + mg['fl_z']; DECK_Z = (fl0 + mg['fl_t'], fl0 + mg['fl_t'] + 2.5)
Z_BRG = BE['z1'] - 11.0                       # lower face of the two stacked 6800ZZ
GROM = (SH['y'] - 6.0, SH['z'] - 16.0)                                    # arm harness grommet (Y, Z), under the shoulder servo
SPR_X, SPR_A = 8.0, 7.0                       # gravity spring |X|, pin radius on the shoulder idler horn
def belly():
    w, d, z0, z1, t = BE['w'], BE['d'], BE['z0'], BE['z1'], P['wall']
    zc = (z0 + z1) / 2
    outer = profile_solid(w, z1 - z0, d, BE['r_top'], BE['r_bot'], BE['er']).translate((0, 0, zc))
    inner = profile_solid(w - 2 * t, z1 - z0 - 2 * t, d - 2 * t, BE['r_top'] - t, max(BE['r_bot'] - t, 0.5), BE['er'] - t).translate((0, 0, zc))
    b = outer.cut(inner)
    b = b.cut(box(-17, 17, -28, 28, z0 - 1, z0 + t + 0.5))                  # opening into the core
    for ix in range(-3, 4):                                                 # speaker grille
        for iz in range(-3, 4):
            if ix * ix + iz * iz <= 10: b = b.cut(cylY(1.0, d / 2 - 4, d / 2 + 1, ix * 3.2, Z_SPK + iz * 3.2))
    b = b.cut(box(-4.5, 4.5, d / 2 - 4, d / 2 + 1, Z_TOF - 2.5, Z_TOF + 2.5))
    for hx in (-10, 10): b = b.cut(cylY(1.55, d / 2 - 4, d / 2 + 1, hx, Z_TOF))
    b = b.union(cylZ(12.0, Z_BRG, z1 - 1, 0, 0)).cut(cylZ(P['b6800'][1] / 2 + 0.05, Z_BRG - 1, Z_BRG + 10.0, 0, 0)).cut(cylZ(5.6, Z_BRG, z1 + 1, 0, 0))   # 2x 6800ZZ stacked
    for s in (1, -1):
        b = b.cut(cylX(10.6, s * (w / 2 - 4), s * (w / 2 + 1), SH['y'], SH['z']))          # shoulder horn passes the wall
        for l in st['holes_f']:                                                            # 4 countersunk M2 into the servo front face
            for dz in (-st['hw'], st['hw']):
                b = b.cut(cylX(1.1, s * (w / 2 - 4), s * (w / 2 + 1), SH['y'] - l, SH['z'] + dz)).cut(cylX(2.0, s * (w / 2 - 1.2), s * (w / 2 + 1), SH['y'] - l, SH['z'] + dz))
        b = b.cut(cylX(3.2, s * (w / 2 - 4), s * (w / 2 + 1), *GROM))
    return b
add("belly", belly(), C_BODY, kind="print", mat="PLA", export="belly")
add("belly_badge", cylY(14.5, BE['d'] / 2 - 0.05, BE['d'] / 2 + 1.2, 0, Z_SPK).cut(cylY(11.0, 0, 99, 0, Z_SPK)), C_CORAL, kind="print", mat="PLA", export="belly_badge")
add("neck_collar", fil(cylZ(9.0, BE['z1'] + 0.05, BE['z1'] + 3.0, 0, 0), 1.0).cut(cylZ(5.6, 0, 300, 0, 0)), C_CORAL, kind="print", mat="PLA", export="neck_collar")
YBK = -BE['d'] / 2 + P['wall'] + 3.0
board("bus_interface_2ch", -20.0, 20.0, YBK, YBK + 5, 80.0, 100.0, 5.0)      # 2 half-duplex channels (74HC126 + 74HC04) on a 40 x 20 protoboard
board("esp32s3_zero", -11.75, 11.75, YBK + 5.5, YBK + 9.5, 80.0, 98.0, 2.5, C_BLK)
board("reg_6v_L_d36v50f6", 17.5, 42.9, -28.0, -2.6, 70.0, 79.5, 7.0, (0.15, 0.45, 0.25))    # Pololu 6 V 5.5 A, flat on the belly floor: left arm + neck
board("reg_6v_R_d36v50f6", -42.9, -17.5, -28.0, -2.6, 70.0, 79.5, 7.0, (0.15, 0.45, 0.25))  # right arm + head tilt
add("mpu6050", box(-40.0, -19.5, 3.0, 18.6, 70.0, 71.6), (0.30, 0.18, 0.50), mass=1.0)
add("max98357a", box(11.6, 31.0, 21.0, 24.0, 68.8, 86.6), (0.30, 0.18, 0.50), mass=1.2)
yfw = BE['d'] / 2 - P['wall']
add("vl53l0x_front", box(-6.35, 6.35, yfw - 3.2, yfw - 0.2, Z_TOF - 9.0, Z_TOF + 4.0), C_BLK, mass=0.6)
add("speaker_28mm", cylY(14.0, yfw - 5.0, yfw - 0.3, 0, Z_SPK), C_BLK, mass=3.5)
add("screws_inserts", box(-2.5, 2.5, -17, -9, 34 + DZ, 40 + DZ), (0.6, 0.6, 0.6), mass=22.0, check=False)
# shoulder STS3215 (axis X, body backwards, horn just outside the belly wall) + gravity spring on the rear idler horn
SHOULDER_HORNS = {}
for s, nm in ((1, "L"), (-1, "R")):
    b_, hf_, hb_ = st_parts((s * X_SC, SH['y'], SH['z']), (s, 0, 0), (0, -1, 0))
    add(f"servo_shoulder_sts3215_{nm}", b_, C_SERVO2, mass=55.0)
    SHOULDER_HORNS[nm] = (hf_, hb_)
    xb = X_SC - HORN_F + 0.4                                               # rear idler horn face (inside the belly)
    add(f"spring_comp_{nm}", cylZ(2.5, 73.0, 92.0, s * SPR_X, SH['y']).union(cylZ(0.8, 72.7, 94.0, s * SPR_X, SH['y'])), C_METAL, mass=1.5)
# neck frame: bolted to both shoulder servos (rear faces), carries the pan servo deck and the spring anchors
def neck_frame():
    f = box(-8.25, 8.25, -22.35, 10.5, *DECK_Z)
    f = f.cut(box(-mg['W'] / 2 - 0.3, mg['W'] / 2 + 0.3, -(mg['L'] - mg['out_off']) - 0.3, mg['out_off'] + 0.3, 0, 300))
    bxc = mg['L'] / 2 - mg['out_off']
    for py in (-bxc - mg['hole_pitch'] / 2, -bxc + mg['hole_pitch'] / 2): f = f.cut(cylZ(0.9, 0, 300, 0, py))
    xr = X_SC - ST_T                                                        # servo rear face |X|
    for s in (1, -1):
        p = box(s * 8.2, s * (xr - 0.2), -20.8, 8.0, 70.0, 112.0)
        p = p.union(box(s * 6.4, s * (xr - 0.2), 8.0, 17.5, 70.0, 72.5)).cut(cylZ(1.0, 69, 74, s * SPR_X, SH['y']))   # spring anchor
        p = p.cut(cylX(10.8, s * 5, s * 14, SH['y'], SH['z']))                                         # idler horn + spring pin
        p = p.cut(box(s * 5, s * 14, SH['y'] - st['conn'][1] - 0.6, SH['y'] - st['conn'][0] + 0.6, SH['z'] - st['conn'][2] - 0.6, SH['z'] + st['conn'][2] + 0.6))   # connectors
        for l in st['holes_b']:
            for dz in (-st['hw'], st['hw']): p = p.cut(cylX(1.1, s * 5, s * 14, SH['y'] - l, SH['z'] + dz))
        f = f.union(p)
        f = f.cut(box(s * 7.9, s * 9.0, SH['y'] - st['conn'][1] - 0.6, SH['y'] - st['conn'][0] + 0.6, DECK_Z[0] - 1, DECK_Z[1] + 1))
    return f
add("neck_frame", neck_frame(), C_FRAME, kind="print", mat="PETG", export="neck_frame")

# ---------------------------------------------------------------- PAN (neck): STS3032 standing, body towards the back (between the shoulder servos)
def pan_servo():
    bxc = mg['L'] / 2 - mg['out_off']
    sv = box(-mg['W'] / 2, mg['W'] / 2, -(mg['L'] - mg['out_off']), mg['out_off'], zb, zb + mg['H'])
    sv = sv.union(box(-mg['W'] / 2, mg['W'] / 2, -bxc - mg['fl_span'] / 2, -bxc + mg['fl_span'] / 2, fl0, fl0 + mg['fl_t']))
    sv = sv.union(cylZ(5.9, zb + mg['H'], Z_PAN_OUT - 2, 0, 0)).union(cylZ(2.4, Z_PAN_OUT - 2, Z_PAN_OUT, 0, 0))
    for py in (-bxc - mg['hole_pitch'] / 2, -bxc + mg['hole_pitch'] / 2): sv = sv.cut(cylZ(1.0, zb, zb + 30, 0, py))
    return sv
add("servo_pan_sts3032", pan_servo(), C_SERVO, mass=20.0)
for i in range(2):
    add(f"bearing_6800_{i}", cylZ(9.5, Z_BRG + 5.0 * i + 0.02, Z_BRG + 5.0 * (i + 1) - 0.02, 0, 0).cut(cylZ(5.0, 0, 300, 0, 0)), C_METAL, mass=5.5)
add("pan_horn_alu", cylZ(9.0, Z_PAN_OUT, Z_PAN_OUT + 2.0, 0, 0).union(cylZ(4.0, Z_PAN_OUT - 2.0, Z_PAN_OUT, 0, 0)), (0.75, 0.2, 0.2), group="pan", mass=2.0, check=False)
coupler = cylZ(7.5, Z_PAN_OUT + 2.05, Z_BRG - 0.3, 0, 0).cut(cylZ(5.05, Z_PAN_OUT + 2.5, Z_BRG, 0, 0))
coupler = coupler.cut(box(-2.6, 2.6, 3, 9, Z_PAN_OUT + 3.0, Z_BRG - 1.0))
for hx in (-6.0, 6.0): coupler = coupler.cut(cylZ(1.0, Z_PAN_OUT, Z_PAN_OUT + 4, hx, 0))
coupler = coupler.cut(cylY(1.25, -9, -4, 0, Z_PAN_OUT + 8.0))                            # M3 grub screw on the tube
add("neck_coupler", coupler, C_FRAME, group="pan", kind="print", mat="PETG", export="neck_coupler")
TUBE_TOP = Z_TILT + 1.0
add("neck_tube_al10x8", cylZ(5.0, Z_PAN_OUT + 2.5, TUBE_TOP, 0, 0).cut(cylZ(4.0, 0, 300, 0, 0)).cut(box(-2.5, 2.5, 3, 6, Z_PAN_OUT + 3.5, Z_BRG - 1.5)), C_METAL, group="pan", mass=6.0)
add("neck_tblock", box(-7, 7, -7.5, 7.5, Z_TILT - 5, Z_TILT + 5).cut(cylZ(5.05, Z_TILT - 6, TUBE_TOP, 0, 0)).cut(cylX(1.55, -8, 8, 0, Z_TILT)).cut(cylY(1.25, -8, -4, 0, Z_TILT - 3.5)).cut(cylX(0.8, 0.5, 8, -2.0, Z_TILT + 2.6)).cut(cylX(0.8, 0.5, 8, 2.0, Z_TILT + 2.6)), C_FRAME, group="pan", kind="print", mat="PETG", export="neck_tblock")

# ---------------------------------------------------------------- HEAD (tilt): 2.4" display behind a smoked acrylic visor, camera above it
YF = HE['yc'] + HE['d'] / 2
VIS = dict(w=72.0, h=52.0, r=14.0, z=ZV - 0.5, t=2.0)                     # visor (CNC-cut smoked acrylic, taped on the flat face)
WIN = dict(w=62.0, h=44.0)                                                 # window in the shell behind the visor
Z_CAM = ZV + 29.5
def head_shell():
    zc = HE['z0'] + HE['h'] / 2; t = P['head_wall']
    outer = profile_solid(HE['w'], HE['h'], HE['d'], HE['r'], HE['r'], HE['er']).translate((0, HE['yc'], zc))
    inner = profile_solid(HE['w'] - 2 * t, HE['h'] - 2 * t, HE['d'] - 2 * t, HE['r'] - t, HE['r'] - t, max(HE['er'] - t, 0.5)).translate((0, HE['yc'], zc))
    h = outer.cut(inner)
    win = cq.Workplane("XZ").sketch().rect(WIN['w'], WIN['h']).vertices().fillet(4).finalize().extrude(-10).translate((0, YF - 5, ZV))
    h = h.cut(win)
    h = h.cut(cylY(3.6, YF - 8, YF + 2, 0, Z_CAM))
    h = h.cut(rbox(-6.5, 6.5, -15.5, 15.5, HE['z0'] - 2, HE['z0'] + 4, 0.0))
    h = h.union(box(-11.5, -8.5, -5, 5, HE['z0'] + 2.5, Z_TILT + 4).cut(cylX(P['b683'][1] / 2 + 0.05, -13, -7, 0, Z_TILT)))   # 683ZZ seat
    return h
add("head_shell", head_shell(), C_BODY, group="tilt", kind="print", mat="PLA", export="head")
x0t = 11.5
by0 = -(mg['L'] - mg['out_off']); by1 = mg['out_off']
tilt = box(x0t, x0t + mg['H'], by0, by1, Z_TILT - mg['W'] / 2, Z_TILT + mg['W'] / 2)
flx = x0t + mg['H'] - mg['fl_z'] - mg['fl_t']; ext = (mg['fl_span'] - mg['L']) / 2
tilt = tilt.union(box(flx, flx + mg['fl_t'], by0 - ext, by1 + ext, Z_TILT - mg['W'] / 2, Z_TILT + mg['W'] / 2))
tilt = tilt.union(cylX(5.9, 9.5, x0t, 0, Z_TILT)).union(cylX(2.4, 7.5, 9.5, 0, Z_TILT))
add("servo_tilt_sts3032", tilt, C_SERVO, group="tilt", mass=20.0)
add("tilt_horn", box(7.05, 8.5, -3.5, 3.5, Z_TILT - 9, Z_TILT + 3), (0.75, 0.2, 0.2), group="pan", mass=1.5, check=False)
add("bearing_683", cylX(3.5, -11.45, -8.55, 0, Z_TILT).cut(cylX(1.5, -99, 99, 0, Z_TILT)), C_METAL, group="tilt", mass=0.5)
add("tilt_pin_m3", cylX(1.5, -12.5, -1.0, 0, Z_TILT).union(cylX(2.8, -14.5, -12.5, 0, Z_TILT)), C_METAL, group="pan", mass=0.8, check=False)
for py in (by0 - ext + 2.3, by1 + ext - 2.3):
    add(f"tilt_post_{'r' if py < 0 else 'f'}", box(flx - 3.5, flx - 0.05, py - 2.2, py + 2.2, HE['z0'] + 3.0, Z_TILT + 3), C_BODY, group="tilt", kind="print", mat="PLA")
yd1 = YF - P['head_wall'] - 0.2; yd0 = yd1 - P['disp'][2]
add("display_ili9341_2in4", box(-P['disp'][0] / 2, P['disp'][0] / 2, yd0, yd1, ZV - P['disp'][1] / 2, ZV + P['disp'][1] / 2), C_BLK, group="tilt", mass=20.0)
add("xiao_esp32s3_sense", box(-10.5, 10.5, 5.0, 22.8, ZV + 20.0, ZV + 35.0), C_BLK, group="tilt", mass=7.0)   # 21 x 17.8 x 15 with the camera board
add("camera_ov3660", box(-4.25, 4.25, YF - 7.5, YF - 3.0, Z_CAM - 4.2, Z_CAM + 4.2).union(cylY(3.4, YF - 3.0, YF - 0.6, 0, Z_CAM)), C_BLK, group="tilt", mass=0.6)
add("antenna_ufl", box(-8, 8, -20, -19, ZV + 10, ZV + 16), (0.6, 0.5, 0.2), group="tilt", mass=0.5, check=False)
vis = cq.Workplane("XZ").sketch().rect(VIS['w'], VIS['h']).vertices().fillet(VIS['r']).finalize().extrude(-VIS['t']).translate((0, YF, VIS['z']))
add("visor_acrylic", vis, C_VISOR, group="tilt", kind="print", mat="acrylic", export="visor", alpha=0.55)
def rrect_y(w, h, r, x, z, y0, t):
    return cq.Workplane("XZ").sketch().rect(w, h).vertices().fillet(r).finalize().extrude(-t).translate((x, y0, z))
for s in (1, -1):                                                         # the face is drawn on the display (eyes follow what the camera tracks)
    nm = 'L' if s > 0 else 'R'
    add(f"eye_{nm}", rrect_y(12.0, 17.0, 5.5, s * 13.0, ZV + 3.0, yd1, 0.3), C_EYE, group="tilt", check=False)
    add(f"eye_glint_{nm}", ellipseY(1.8, 1.8, yd1 + 0.3, yd1 + 0.45, s * 13.0 - 2.6, ZV + 7.5), C_WHITE, group="tilt", check=False)
    add(f"cheek_{nm}", ellipseY(4.5, 2.4, yd1, yd1 + 0.3, s * 25.0, ZV - 8.0), C_PINK, group="tilt", check=False)
add("smile", cylY(3.2, yd1, yd1 + 0.3, 0, ZV - 9.0).cut(cylY(2.2, yd1 - 1, yd1 + 1, 0, ZV - 9.0)).cut(box(-6, 6, yd1 - 1, yd1 + 1, ZV - 9.0, ZV)), C_EYE, group="tilt", check=False)
for s, nm in ((1, "L"), (-1, "R")):
    xw = s * HE['w'] / 2
    add(f"ear_{nm}", fil(cylX(10.0, xw - s * 3.0, xw + s * 4.0, HE['yc'], ZV), 1.5).cut(cylX(4.0, xw + s * 2.5, xw + s * 5.0, HE['yc'], ZV)), C_CORAL, group="tilt", kind="print", mat="PLA", export="ear" if s > 0 else None)
add("antenna", cylZ(1.5, HE['z0'] + HE['h'] - 3, HE['z0'] + HE['h'] + 12, 0, -4).union(sphere(4.0, (0, -4, HE['z0'] + HE['h'] + 15))), C_CORAL, group="tilt", kind="print", mat="PLA")

# ---------------------------------------------------------------- ARMS: shoulder pitch, abduction, elbow, wrist pitch (STS3215, dual horn forks), wrist roll + gripper (SCS0009)
E_Z = SH['z'] - L1; W_Z = E_Z - L2
XR = X_AB - 2.0                               # wrist-roll axis |X| and gripper centre
ARM_WX, ARM_WY, LEG_T, ARM_WALL = 18.6, 21.7, 3.0, 2.4   # arm box half-width (X), half-depth incl. legs (Y), fork leg, walls
FA_WY = 15.2                                  # forearm half-depth
FA_R = FA_WY + 0.3                            # forearm half-depth in the arm plane (2D keep-out)
UA_BOT = E_Z + 25.0                           # upper arm box bottom: the forearm (radius < 24.5) turns under it
UA_TOP = SH['z'] - 17.0                       # upper arm box top: the abduction servo short end (radius 16.1) turns above it
FA_TOP = E_Z - 16.6                           # forearm top: the elbow servo short end turns above it
FA_BOT = W_Z + 16.0                           # forearm bottom: clear of the wrist servo connectors (13-15 above the axis)
WB_TOP = W_Z - 16.6                           # wrist block bridge (same rule)
Z_RO = W_Z - 47.8                             # roll output face (the SCS0009 stands on it, base under the bridge)
es = P['es']
ES_TOP = es['H'] + es['hump_h']               # SCS0009 base -> output face
ES_EXT = (es['fl_span'] - es['L']) / 2        # flange overhang at each end
ES_HOLE = es['hp'] / 2                        # flange holes +- from the body centre (official drawing: 28.4 mm)
HX_O, HX_I = 17.4, 16.0                       # hand outer / inner half-width (X, around XR)
HY_O, HY_I = 14.4, 13.0                       # hand outer / inner half-depth (Y)
FY = 6.0                                      # finger pivots at SH.y +- FY (gear pitch radius 6, module 1, 12 teeth)
F_Z = Z_RO - 2.8 - 0.2 - (es['L'] - es['out_off'] + ES_EXT)   # pivot height: servo flange touches the hand roof
FP = (HX_I - 0.3, HX_I - 3.3)                 # finger plane |X - XR| (on the inner side of the hand)
LG = W_Z - (F_Z - 12.0)
H_BOT = F_Z - 11.0                            # bottom of the hand side cheeks (below the lower servo tab)
SPRING = dict(F=19.0, a=SPR_A / 1000)         # gravity spring: ~19 N on a 7 mm pin -> 0.13 N*m (about half the arm's own weight)
def es_servo_x(s, xb, d, yc, zc_out, along):
    """SCS0009, output axis along X at (yc, zc_out): base face at |X| = xb, output face at xb + d * ES_TOP."""
    X = lambda t: s * (xb + d * t)
    za = zc_out - along * es['out_off']; zb_ = zc_out + along * (es['L'] - es['out_off'])
    sv = box(X(0), X(es['H']), yc - es['W'] / 2, yc + es['W'] / 2, za, zb_)
    sv = sv.union(box(X(es['H'] - 0.01), X(ES_TOP), yc - es['W'] / 2, yc + es['W'] / 2, za, za + along * es['hump_l']))
    sv = sv.union(box(X(es['fl_h']), X(es['fl_h'] + es['fl_t']), yc - es['W'] / 2, yc + es['W'] / 2, za - along * ES_EXT, zb_ + along * ES_EXT))
    sv = sv.union(cylX(2.0, X(ES_TOP - 0.01), X(ES_TOP + es['spl']), yc, zc_out))
    zm = (za + zb_) / 2
    for hz in (zm - ES_HOLE, zm + ES_HOLE): sv = sv.cut(cylX(0.9, X(es['fl_h'] - 1), X(es['fl_h'] + 3), yc, hz))
    return sv
def plate_x(pts_yz, x_a, x_b):
    """plate normal to X: polygon in (Y, Z) extruded between x_a and x_b."""
    return cq.Workplane("YZ").polyline(pts_yz).close().extrude(abs(x_b - x_a)).translate((min(x_a, x_b), 0, 0))
def plate_y(pts_xz, y_a, y_b):
    return cq.Workplane("XZ").polyline(pts_xz).close().extrude(-abs(y_b - y_a)).translate((0, min(y_a, y_b), 0))
def fork_x(xc, zc, z_to, half, x_in, x_out, y=None):
    """pair of fork legs normal to X (inner faces on the two horns at xc +- x_in), hub r 12 on (y, zc), bar down to z_to."""
    y = SH['y'] if y is None else y
    pts = [(y - 12.0, zc), (y - 12.0, z_to + 2.0), (y - half, z_to), (y + half, z_to), (y + 12.0, z_to + 2.0), (y + 12.0, zc)]
    f = None
    for sx in (-1, 1):
        a, b = xc + sx * x_in, xc + sx * x_out
        l = plate_x(pts, a, b).union(cylX(12.0, a, b, y, zc))
        for hh in horn_holes((xc, y, zc), 'x', min(a, b) - 1, max(a, b) + 1): l = l.cut(hh)
        f = l if f is None else f.union(l)
    return f
ARM_JOINTS = {}
for s, nm in ((1, "L"), (-1, "R")):
    G = {k: f"{k}{nm}" for k in ("sh", "ab", "el", "wr", "ro", "ga", "gb")}
    xc = s * X_AB
    hf_, hb_ = SHOULDER_HORNS[nm]
    add(f"horn_shoulder_{nm}", hf_, C_METAL, group=G['sh'], mass=3.0, check=False)
    add(f"horn_shoulder_idler_{nm}", hb_, C_METAL, group=G['sh'], mass=2.0, check=False)
    add(f"spring_pin_{nm}", cylX(1.25, s * (X_SC - HORN_F - 1.6), s * (X_SC - HORN_F + 0.5), SH['y'], SH['z'] + SPR_A).union(cylX(2.0, s * (X_SC - HORN_F - 1.6), s * (X_SC - HORN_F - 0.6), SH['y'], SH['z'] + SPR_A)), C_METAL, group=G['sh'], mass=0.5)
    # shoulder bracket (sh): 2 mm aluminium sheet, CNC cut and bent in U: plate on the shoulder horn, two cheeks on the abduction servo faces
    xp0, xp1 = BE['w'] / 2 + 0.6, BE['w'] / 2 + 2.6
    yc0, yc1 = ST_T + 0.05, ST_T + 2.05
    br = box(s * xp0, s * xp1, SH['y'] - yc1, SH['y'] + yc1, SH['z'] - 13.0, SH['z'] + 37.0)
    for sy in (-1, 1):
        ch = box(s * xp0, s * (X_AB + ST_W + 1.0), SH['y'] + sy * yc0, SH['y'] + sy * yc1, SH['z'] + 4.0, SH['z'] + 37.0)
        br = br.union(ch)
    br = br.cut(cylY(10.6, SH['y'] - yc1 - 1, SH['y'] + yc1 + 1, xc, SH['z']))                       # abduction horns turn here
    br = br.cut(box(xc - 9.8, xc + 9.8, SH['y'] - yc1 - 1, SH['y'] - yc0 + 0.5, SH['z'] + st['conn'][0] - 0.8, SH['z'] + st['conn'][1] + 0.8))   # rear connectors
    for hh in horn_holes((0, SH['y'], SH['z']), 'x', s * (xp0 - 1), s * (xp1 + 1)): br = br.cut(hh)
    for sy, ls in ((1, st['holes_f']), (-1, st['holes_b'])):
        for l in ls:
            for dx in (-st['hw'], st['hw']): br = br.cut(cylY(1.1, SH['y'] + sy * (yc0 - 1), SH['y'] + sy * (yc1 + 1), xc + dx, SH['z'] + l))
    br = fil(br, 1.0, "|X")
    add(f"shoulder_bracket_{nm}", br, C_METAL, group=G['sh'], kind="print", mat="Al", export="shoulder_bracket" if s > 0 else None)
    b_, hf_, hb_ = st_parts((xc, SH['y'], SH['z']), (0, 1, 0), (0, 0, 1))      # abduction: axis along Y, body up inside the bracket
    add(f"servo_abd_sts3215_{nm}", b_, C_SERVO2, group=G['sh'], mass=55.0)
    add(f"horn_abd_{nm}", hf_, C_METAL, group=G['ab'], mass=3.0, check=False)
    add(f"horn_abd_idler_{nm}", hb_, C_METAL, group=G['ab'], mass=2.0, check=False)
    # upper arm (ab): two legs on the abduction horns + box around the top of the elbow servo (its screws join the two halves)
    def ua_leg(ya, yb):
        pts = [(X_AB - 12.0, SH['z']), (X_AB - 12.0, UA_TOP + 6.6), (X_AB - ARM_WX, UA_TOP), (X_AB - ARM_WX, UA_BOT), (X_AB + ARM_WX, UA_BOT), (X_AB + ARM_WX, UA_TOP), (X_AB + 12.0, UA_TOP + 6.6), (X_AB + 12.0, SH['z'])]
        l = plate_y([(s * x, z) for x, z in pts], ya, yb).union(cylY(12.0, ya, yb, xc, SH['z']))
        for hh in horn_holes((xc, 0, SH['z']), 'y', ya - 1, yb + 1): l = l.cut(hh)
        return l
    ua = ua_leg(SH['y'] + HORN_F + 0.05, SH['y'] + ARM_WY).union(ua_leg(SH['y'] - ARM_WY, SH['y'] - HORN_F - 0.05))
    for sx in (-1, 1): ua = ua.union(box(xc + sx * (ST_T + 0.3), xc + sx * ARM_WX, SH['y'] - HORN_F - 0.5, SH['y'] + HORN_F + 0.5, UA_BOT, UA_TOP))
    ua = ua.union(box(xc - ARM_WX, xc + ARM_WX, SH['y'] - HORN_F - 0.5, SH['y'] + HORN_F + 0.5, UA_TOP - ARM_WALL, UA_TOP))
    for sx, l in ((s, st['holes_f'][1]), (-s, st['holes_b'][1])):                  # elbow servo: 2 screws per side through the walls
        for dy in (-st['hw'], st['hw']): ua = ua.cut(cylX(1.1, xc + sx * ST_T, xc + sx * (ARM_WX + 1), SH['y'] + dy, E_Z + l))
    ua = ua.cut(box(xc - 9.0, xc + 9.0, SH['y'] - 5.0, SH['y'] + 5.0, UA_TOP - ARM_WALL - 1, UA_TOP + 1))   # cable pass
    add(f"upper_arm_{nm}", fil(ua, 0.8, "|Y"), C_BODY, group=G['ab'], kind="print", mat="PETG", export="upper_arm" if s > 0 else None)
    b_, hf_, hb_ = st_parts((xc, SH['y'], E_Z), (s, 0, 0), (0, 0, 1))         # elbow: axis X, body up inside the upper arm
    add(f"servo_elbow_sts3215_{nm}", b_, C_SERVO2, group=G['ab'], mass=55.0)
    add(f"horn_elbow_{nm}", hf_, C_METAL, group=G['el'], mass=3.0, check=False)
    add(f"horn_elbow_idler_{nm}", hb_, C_METAL, group=G['el'], mass=2.0, check=False)
    # forearm (el): fork on the elbow horns + box around the top of the wrist servo
    fa = fork_x(xc, E_Z, FA_TOP - ARM_WALL, FA_WY, HORN_F + 0.05, HORN_F + LEG_T)
    for sx in (-1, 1):
        fa = fa.union(box(xc + sx * (ST_T + 0.3), xc + sx * ARM_WX, SH['y'] - FA_WY, SH['y'] + FA_WY, FA_BOT, FA_TOP))
        fa = fa.union(box(xc - ARM_WX, xc + ARM_WX, SH['y'] + sx * (FA_WY - ARM_WALL), SH['y'] + sx * FA_WY, FA_BOT, FA_TOP))
    fa = fa.union(box(xc - HORN_F - LEG_T, xc + HORN_F + LEG_T, SH['y'] - FA_WY, SH['y'] + FA_WY, FA_TOP - ARM_WALL, FA_TOP))
    for sx, l in ((s, st['holes_f'][1]), (-s, st['holes_b'][1])):
        for dy in (-st['hw'], st['hw']): fa = fa.cut(cylX(1.1, xc + sx * ST_T, xc + sx * (ARM_WX + 1), SH['y'] + dy, W_Z + l))
    fa = fa.cut(box(xc - 9.0, xc + 9.0, SH['y'] - 5.0, SH['y'] + 5.0, FA_TOP - ARM_WALL - 1, FA_TOP + 1))
    add(f"forearm_{nm}", fa, C_BODY, group=G['el'], kind="print", mat="PETG", export="forearm" if s > 0 else None)
    b_, hf_, hb_ = st_parts((xc, SH['y'], W_Z), (s, 0, 0), (0, 0, 1))         # wrist pitch: axis X, body up inside the forearm
    add(f"servo_wrist_sts3215_{nm}", b_, C_SERVO2, group=G['el'], mass=55.0)
    add(f"horn_wrist_{nm}", hf_, C_METAL, group=G['wr'], mass=3.0, check=False)
    add(f"horn_wrist_idler_{nm}", hb_, C_METAL, group=G['wr'], mass=2.0, check=False)
    # wrist block (wr): fork on the wrist horns + housing of the roll servo (axis along the hand)
    wb = fork_x(xc, W_Z, WB_TOP - ARM_WALL, 10.0, HORN_F + 0.05, HORN_F + LEG_T)
    wb = wb.union(box(xc - HORN_F - LEG_T, xc + HORN_F + LEG_T, SH['y'] - 10.0, SH['y'] + 10.0, WB_TOP - ARM_WALL, WB_TOP))
    hs_env = rbox(s * (XR - 12.4), s * (XR + 23.7), SH['y'] - 8.4, SH['y'] + 8.4, WB_TOP - 1.0, Z_RO + 0.2, 2.5)
    pocket = rbox(s * (XR - 11.0), s * (XR + 22.3), SH['y'] - 7.0, SH['y'] + 7.0, WB_TOP - ARM_WALL - 0.01, Z_RO + 1.6, 1.5)
    hs = hs_env.cut(pocket).cut(cylZ(2.8, Z_RO - 1, Z_RO + 2, s * XR, SH['y']))
    wb = wb.union(hs).cut(pocket)
    zro = Z_RO + es['spl']; zrb = zro + ES_TOP; zrf = zrb - es['fl_h']                 # roll servo: output face, base, flange top
    xr0 = XR - es['out_off']; xr1 = xr0 + es['L']; xrc = (xr0 + xr1) / 2
    holes = []
    for hx in (xrc - ES_HOLE, xrc + ES_HOLE):                                       # roll servo tabs (screws along Z, on the seam)
        x0_, x1_ = (XR - 11.3, hx + 1.9) if hx < XR else (hx - 1.9, XR + 22.5)
        t = box(s * x0_, s * x1_, SH['y'] - 5.6, SH['y'] + 7.0, zrf, zrf + 4.0).intersect(hs_env)
        wb = wb.union(t); holes.append(cylZ(0.8, zrf - 0.5, zrf + 6, s * hx, SH['y']))
    wb = wb.cut(cylY(1.6, SH['y'] - 9.4, SH['y'] - 6.5, s * (XR + 8.0), Z_RO + 6.0))   # grip servo cable enters here
    for h in holes: wb = wb.cut(h)
    add(f"wrist_block_{nm}", wb, C_BODY, group=G['wr'], kind="print", mat="PETG", export="wrist_block" if s > 0 else None)
    rsv = box(s * xr0, s * xr1, SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, zrb - es['H'], zrb)
    rsv = rsv.union(box(s * xr0, s * (xr0 + es['hump_l']), SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, zro, zrb - es['H'] + 0.01))
    rsv = rsv.union(box(s * (xr0 - ES_EXT), s * (xr1 + ES_EXT), SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, zrf - es['fl_t'], zrf))
    rsv = rsv.union(cylZ(2.0, Z_RO, zro + 0.01, s * XR, SH['y']))
    for hx in (xrc - ES_HOLE, xrc + ES_HOLE): rsv = rsv.cut(cylZ(0.9, zrf - 2, zrf + 1, s * hx, SH['y']))
    add(f"servo_roll_{nm}", rsv, C_SERVO2, group=G['wr'], mass=13.0)
    # ---- gripper (ro): hand body + removable inner cheek (cover); finger A on the servo horn, finger B on an M2 through-pin
    ya, yb = SH['y'] + FY, SH['y'] - FY
    add(f"roll_horn_{nm}", cylZ(6.0, Z_RO - 1.3, Z_RO - 0.05, s * XR, SH['y']), C_WHITE, group=G['ro'], mass=0.3, check=False)
    h_env = rbox(s * (XR - HX_O), s * (XR + HX_O), SH['y'] - HY_O, SH['y'] + HY_O, H_BOT, Z_RO - 1.4, 3.0)
    hand = h_env.cut(box(s * (XR - HX_I), s * (XR + HX_I), SH['y'] - HY_I, SH['y'] + HY_I, H_BOT - 1, Z_RO - 2.8))
    hand = hand.cut(box(s * (XR - HX_I), s * (XR + HX_I), SH['y'] - HY_O - 1, SH['y'] + HY_O + 1, H_BOT - 1, F_Z + 0.5))   # open front/back below the pivots: fingers swing out
    xg0 = XR - HX_I + 3.3 + es['spl'] - 0.3                                        # servo output face (spline ends inside finger A)
    xgb = xg0 + ES_TOP; xgfl = xgb - es['fl_h'] - es['fl_t']                        # base face, flange (output-side face)
    zfc_g = F_Z - es['out_off'] + es['L'] / 2
    for hz in (zfc_g - ES_HOLE, zfc_g + ES_HOLE):
        if hz > F_Z:   # upper tab hangs from the roof towards the +Y wall
            t = box(s * (xgfl + es['fl_t']), s * (xgfl + es['fl_t'] + 4.0), ya - 3.0, SH['y'] + HY_I + 0.5, hz - 1.9, Z_RO - 2.7)
        else:          # lower tab: bar under the servo, to the outer cheek
            t = box(s * (xgfl + es['fl_t']), s * (XR + HX_I + 0.5), ya - 3.0, ya + 3.0, hz - 1.9, F_Z - es['out_off'] - 0.2)
        hand = hand.union(t).cut(cylX(0.8, s * (xgfl - 1), s * (xgfl + es['fl_t'] + 5.0), ya, hz))
    hand = hand.cut(cylZ(1.6, Z_RO - 3.5, Z_RO - 1.0, s * XR, SH['y']))           # horn centre screw
    for dx in (-5.0, 5.0): hand = hand.cut(cylZ(0.8, Z_RO - 3.5, Z_RO - 1.0, s * (XR + dx), SH['y']))   # 2 horn screws
    hand = hand.cut(cylY(1.4, SH['y'] - HY_O - 1, SH['y'] - HY_I + 1, s * (XR + 8.0), Z_RO - 4.3))      # grip servo cable exit
    for (py, pz) in ((yb, F_Z), (yb, Z_RO - 8.0)):                                  # 2 M2x35 through-bolts close the cover, nuts recessed
        hand = hand.union(cylX(3.0, s * (XR + HX_I - 0.5), s * (XR + HX_I - 4.0), py, pz).intersect(h_env)).cut(cylX(1.1, -99, 99, py, pz))
        hand = hand.cut(cylX(2.4, s * (XR + HX_O - 2.1), s * (XR + HX_O + 1), py, pz))
    hand = hand.union(cylX(2.0, s * (XR - HX_I - 0.5), s * (XR - HX_I + 1.0), ya, F_Z))   # counter-bearing stub for finger A (on the cover)
    hand = hand.cut(cylX(1.1, -99, 99, yb, F_Z))
    add(f"hand_{nm}", hand, C_BODY, group=G['ro'], kind="print", mat="PLA", export="hand" if s > 0 else None)
    for i, (py, pz, x_a) in enumerate(((yb, F_Z, XR - HX_I + 3.3 + 0.2), (yb, Z_RO - 8.0, XR - HX_I + 0.1))):   # spacer tubes on the bolts
        add(f"hand_spacer_{i}_{nm}", cylX(2.5, s * x_a, s * (XR + HX_I - 4.05), py, pz).cut(cylX(1.15, -99, 99, py, pz)), C_BODY, group=G['ro'], kind="print", mat="PLA")
        add(f"bolt_m2x35_hand_{i}_{nm}", cylX(1.0, s * (XR - HX_O - 0.5), s * (XR + HX_O - 0.3), py, pz).union(cylX(1.9, s * (XR - HX_O - 0.5), s * (XR - HX_O - 2.0), py, pz)).union(cylX(2.2, s * (XR + HX_O - 1.9), s * (XR + HX_O - 0.3), py, pz)), C_METAL, group=G['ro'], mass=0.9, check=False)
    gsv = es_servo_x(s, xgb, -1, ya, F_Z, +1)
    add(f"servo_grip_{nm}", gsv, C_SERVO2, group=G['ro'], mass=13.0)
    GHORN = cylX(3.8, s * (xg0 + 0.05), s * (xg0 - es['spl'] - 0.5), ya, F_Z).union(box(s * (xg0 - es['spl'] - 0.5), s * (xg0 - es['spl'] - 1.9), ya - 2.0, ya + 2.0, F_Z, F_Z - 9.0))
    for gk, py, sy in (("ga", ya, +1), ("gb", yb, -1)):
        xa_, xb_ = XR - FP[0], XR - FP[1]                                           # finger plane |X|
        fg = cylX(4.5, s * xa_, s * xb_, py, F_Z)                                   # hub
        fg = fg.union(box(s * xa_, s * xb_, py - 2.6, py + 2.6, F_Z, F_Z - 13.0))   # web
        fg = fg.union(box(s * xa_, s * (XR + 10.0), py + sy * 2.6, py - sy * 3.6, F_Z - 13.0, F_Z - 20.5))   # wide jaw under the servo
        for k in (-1, 0, 1):                                                        # sector gear facing the other finger
            ang = (180 if sy > 0 else 0) + k * 30 + (0 if sy > 0 else 15)
            tooth = box(s * xa_, s * xb_, py + 5.2, py + 7.0, F_Z - 0.7, F_Z + 0.7).rotate((0, py, F_Z), (1, py, F_Z), ang)
            fg = fg.union(tooth)
        fg = fg.union(cylX(5.6, s * xa_, s * xb_, py, F_Z).intersect(box(-99, 99, py - sy * 7, py - sy * 0.5, F_Z - 4.5, F_Z + 4.5)))
        if sy > 0:   # finger A: horn pocket on the servo side, counter-bearing hole on the cover side
            fg = fg.cut(cylX(2.15, s * (xa_ - 1), s * (xa_ + 1.0), py, F_Z)).cut(GHORN)
        else:
            fg = fg.cut(cylX(1.15, s * (xa_ - 1), s * (xb_ + 1), py, F_Z))
        fg = fg.clean()
        add(f"finger_{gk[1]}_{nm}", fg, C_BODY, group=G[gk], kind="print", mat="PETG", export=f"finger_{gk[1]}" if s > 0 else None)
        add(f"finger_pad_{gk[1]}_{nm}", box(s * (xa_ + 1.0), s * (XR + 9.0), py - sy * 3.6, py - sy * 4.6, F_Z - 14.0, F_Z - 20.0), C_CORAL, group=G[gk], kind="print", mat="TPU", check=False)
    add(f"grip_horn_{nm}", GHORN, C_WHITE, group=G['ga'], mass=0.2, check=False)
    ARM_JOINTS[nm] = G

# ---------------------------------------------------------------- CABLES (bundles, waypoints in free space)
cable("cable_battery", [(0, CELL_Y - 33.6, 30), (0, CELL_Y - 35.5, 40), (0, CELL_Y - 35.5, 52), (0, -30, 56.2)], 1.4, "red", conductors="B+ B- (2S2P) + bilanciamento", awg=18)
cable("cable_switch", [(-6, -31, 56.2), (-8, -36, 45), (-8, -46.5, 27)], 1.2, "red", conductors="BMS -> interruttore", awg=20)
cable("cable_power_rails", [(-11, -46.5, 27), (-15, -36.5, 40), (-15, -36.5, 56), (-15, -27, 64), (-20, -20, 69.5)], 1.3, "blk", conductors="interruttore -> 2× D36V50F6, MP1584 logica, TB6612 VM", awg=20)
cable("cable_servo_rail", [(20, -20, 80.5), (0, -24, 84), (-20, -20, 80.5)], 1.2, "red", conductors="6 V sinistro / destro -> braccia, collo e testa", awg=20)
cable("cable_motor_L", [(-12.5, -YT, ZT + 7.5), (-8, -36.5, 58), (-6, 12, 58), (-4, 16, 57)], 1.1, "yel", conductors="M+ M- 3V3 GND A B", awg=26)
cable("cable_motor_R", [(12.5, YT, ZT + 7.5), (8, 36.5, 58), (6, 28, 57)], 1.1, "yel", conductors="M+ M- 3V3 GND A B", awg=26)
cable("cable_core_to_belly", [(-2, 22, 59.5), (-2, 22, 68), (-14, 0, 75), (-14, -23, 82)], 1.3, "blu", conductors="I2C, PWM/DIR motori, encoder, ToF cliff, SPI flusso ottico", awg=28)
for s, nm in ((1, "L"), (-1, "R")):
    cable(f"cable_arm_base_{nm}", [(s * 15, YBK + 5.5, 84), (s * 30, -12, 82.5), (s * 40, GROM[0], GROM[1]), (s * (BE['w'] / 2 + 1.0), GROM[0], GROM[1])], 1.5, "blu",
          conductors="bus ST (spalla, apertura, gomito, polso) + bus SC (rotazione, pinza): V+ GND DATA-ST DATA-SC", awg=22)
    cable(f"cable_arm_loop_{nm}", [(s * (BE['w'] / 2 + 1.5), GROM[0], GROM[1]), (s * (BE['w'] / 2 + 1.5), SH['y'] - 20.5, SH['z'] - 4), (s * X_AB, SH['y'] - 20.5, SH['z'] + 14.0)], 1.5, "blu", group=f"sh{nm}",
          conductors="anello di servizio spalla -> connettore servo apertura", awg=24)
    cable(f"cable_arm_upper_{nm}", [(s * (X_AB - 6.0), SH['y'] - 15.6, SH['z'] - 18), (s * (X_AB - 6.0), SH['y'] - 15.6, E_Z + 20), (s * (X_AB - 17.4), SH['y'] - 9.0, E_Z + 14)], 1.2, "blu", group=f"ab{nm}", conductors="catena ST + SC (4 fili)", awg=24)
    cable(f"cable_arm_fore_{nm}", [(s * (X_AB - 17.4), SH['y'] - 16.5, E_Z - 6), (s * (X_AB - 12.0), SH['y'] - 16.5, E_Z - 22), (s * (X_AB - 12.0), SH['y'] - 16.5, FA_BOT + 2), (s * (X_AB - 17.4), SH['y'] - 9.0, W_Z + 14)], 1.1, "blu", group=f"el{nm}", conductors="catena ST + SC (4 fili)", awg=24)
    cable(f"cable_hand_{nm}", [(s * (XR + 12.0), SH['y'] + FY, F_Z + 18.8), (s * (XR + 8.0), SH['y'] - 2.0, Z_RO - 4.3), (s * (XR + 8.0), SH['y'] - HY_O - 0.8, Z_RO - 4.3)], 0.6, "blu", group=f"ro{nm}", conductors="bus SC -> servo pinza", awg=28)
    cable(f"cable_hand_loop_{nm}", [(s * (XR + 8.0), SH['y'] - 6.4, Z_RO + 6.0), (s * (XR + 8.0), SH['y'] - 9.6, Z_RO + 6.0), (s * (XR + 8.0), SH['y'] - 16.0, Z_RO + 3.0), (s * (XR + 8.0), SH['y'] - 16.0, Z_RO + 0.7)], 0.6, "blu", group=f"wr{nm}", conductors="anello bus SC (rotazione ±90°)", awg=28)
    cable(f"cable_arm_wrist_{nm}", [(s * (X_AB - 17.4), SH['y'] - 9.0, W_Z + 12), (s * (XR - 9.0), SH['y'] - 9.6, WB_TOP - 4), (s * (XR - 9.0), SH['y'] - 9.6, Z_RO + 3)], 0.6, "blu", group=f"wr{nm}", conductors="bus SC polso -> rotazione", awg=28)
cable("cable_neck_base", [(-12, YBK + 5.5, 98), (-6, -14, 101), (-1, 6.5, 73.5 + DZ)], 1.6, "wht", conductors="5V 6V GND GND TX RX DATA-ST", awg=28)
cable("cable_neck_tube", [(0, 0, Z_PAN_OUT + 7.5), (0, 0, TUBE_TOP - 0.5)], 1.7, "wht", group="pan", conductors="7 fili Ø0.9 mm nel tubo Ø8", awg=28)
cable("cable_head", [(0, -3, Z_TILT + 6), (0, -12, ZV - 4), (0, -6, ZV + 22), (0, 4, ZV + 23.8)], 1.4, "wht", group="tilt", conductors="alimentazione + UART + tilt", awg=28)
cable("cable_display", [(-6, 8, ZV + 23.8), (-14, 20, ZV + 18), (-14, yd0 - 1.5, ZV + 15)], 1.0, "blk", group="tilt", conductors="SPI display (8)", awg=30)
print(f"model built: {len(PARTS)} solids, {time.time() - t0:.1f}s", flush=True)

