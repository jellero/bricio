"""Bricio v6 - "senso del corpo": serial bus servos with position / load / temperature feedback.

STS3032 (MG90S footprint) on neck, head, shoulders, abduction, elbows; SCS0009 on wrists, rolls, grippers.
Two separate half-duplex buses (ST and SC protocols are not mixed), each on its own 6 V 5.5 A regulator.

v2: 4-axis arms (shoulder MG90S, elbow / wrist / gripper ES9051, geared two-finger gripper),
restyled head / belly / track fenders, all v1 interference problems fixed.
World frame: X = lateral (+ = robot's left), Y = forward, Z = up. mm, g.
Run:  python bricio6_cad.py        (GLB_ONLY=1 skips the checks and reuses report.json)
"""
import math, json, os, time
import cadquery as cq
from cadquery import Vector as V, Location as Loc

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out6"); os.makedirs(OUT, exist_ok=True)
PI = math.pi
t0 = time.time()

# ---------------------------------------------------------------- primitives
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted([x0, x1]); y0, y1 = sorted([y0, y1]); z0, z1 = sorted([z0, z1])
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def cyl(r, h, p, d): return cq.Workplane().add(cq.Solid.makeCylinder(r, h, V(*p), V(*d)))
def cylX(r, x0, x1, y, z):
    x0, x1 = sorted([x0, x1]); return cyl(r, x1 - x0, (x0, y, z), (1, 0, 0))
def cylY(r, y0, y1, x, z):
    y0, y1 = sorted([y0, y1]); return cyl(r, y1 - y0, (x, y0, z), (0, 1, 0))
def cylZ(r, z0, z1, x, y):
    z0, z1 = sorted([z0, z1]); return cyl(r, z1 - z0, (x, y, z0), (0, 0, 1))
def sphere(r, p): return cq.Workplane().sphere(r).translate(p)
def fil(w, r, sel=None):
    try: return (w.edges(sel) if sel else w.edges()).fillet(r)
    except Exception: return w
def rbox(x0, x1, y0, y1, z0, z1, r):
    b = box(x0, x1, y0, y1, z0, z1)
    r = min(r, 0.45 * min(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)))
    return fil(b, r) if r > 0.05 else b
def rvbox(x0, x1, y0, y1, z0, z1, r): return fil(box(x0, x1, y0, y1, z0, z1), r, "|Z")
def profile_solid(w, h, depth, r_top, r_bot, edge_r):
    """front-view (X,Z) rounded rectangle extruded along Y, centred on origin."""
    sk = cq.Sketch().rect(w, h)
    if r_top > 0: sk = sk.vertices(">Y").fillet(r_top)
    if r_bot > 0: sk = sk.vertices("<Y").fillet(r_bot)
    s = cq.Workplane("XY").placeSketch(sk).extrude(depth / 2, both=True)
    if edge_r > 0: s = fil(s, edge_r, ">Z or <Z")
    return s.rotate((0, 0, 0), (1, 0, 0), 90)
def slotX(x0, x1, p0, p1, r):
    """capsule in the (Y,Z) plane between points p0,p1 with radius r, extruded along X."""
    (y0, z0), (y1, z1) = p0, p1
    L = math.hypot(y1 - y0, z1 - z0); ang = math.degrees(math.atan2(z1 - z0, y1 - y0))
    sk = cq.Sketch().slot(L, 2 * r)
    w = cq.Workplane("YZ").placeSketch(sk).extrude(abs(x1 - x0))
    w = w.rotate((0, 0, 0), (1, 0, 0), ang).translate((min(x0, x1), (y0 + y1) / 2, (z0 + z1) / 2))
    return w
def ellipseY(rx, rz, y0, y1, x, z):
    return cq.Workplane("XZ").ellipse(rx, rz).extrude(-(y1 - y0)).translate((x, y0, z))
def fused(*ws):
    a = ws[0]
    for b in ws[1:]: a = a.union(b)
    return a

# ---------------------------------------------------------------- parameters
P = dict(cell_d=18.4, cell_l=65.2,
         n20_gb=(9.0, 12.0, 10.0), n20_can_d=12.0, n20_can_l=15.0, n20_enc_l=5.5,
         mg90s=dict(L=23.2, W=12.1, H=22.5,   # STS3032 (distributor: 23.2 x 12.1 x 28.5, 20 g; MG90S-like layout assumed)
                    fl_span=32.5, fl_z=15.9, fl_t=2.5, top=28.5, out_off=5.5, hole_pitch=27.8),
         es=dict(L=23.25, W=12.1, H=21.0, hump_l=15.15, hump_h=4.2, spl=3.1, out_off=5.95, fl_h=16.7, fl_t=1.7, fl_span=32.5, hp=28.4),  # SCS0009, from the official SC09 STEP (Waveshare)
         disp=(58.0, 35.0, 4.0), xiao=(21.0, 17.8, 9.0), jewel=(23.3, 3.3),
         b6800=(10.0, 19.0, 5.0), b683=(3.0, 7.0, 3.0), b624=(4.0, 13.0, 5.0), mr105=(5.0, 10.0, 4.0), wall=2.0, head_wall=1.8)
PITCH, NTEETH = 6.0, 14
RS = NTEETH * PITCH / (2 * PI)                # 13.37 sprocket pitch radius
TW = 36.0                                     # track width (wide)
CORE = dict(x=22.0, y=53.0, z0=12.0, z1=66.0, w=3.0)   # narrow central chassis between the tracks
GAP = 2.5
TX = CORE['x'] + GAP + TW / 2                # 42.5 track centre |X|
WZ = RS + 2.9                                 # bottom wheel axis height
ZT = 46.0                                     # top wheel axis height (tall track, climbing ramps)
YB = 44.0                                     # bottom wheels |Y| (ground contact): longer base, the arms tip the robot forward less
LINK_T = 2.4; GROUSER_H = 1.6; GTOOTH_H = 3.2; KNUCKLE_R = 1.7
RIM_R = RS - LINK_T / 2 - 0.6
DZ = 38.0                                     # everything above the drive base sits this much higher than v3
BE = dict(w=70.0, d=66.0, z0=28.0 + DZ, z1=86.0 + DZ, r_top=26.0, r_bot=10.0, er=10.0)
HE = dict(w=96.0, h=74.0, d=68.0, yc=2.0, z0=105.0 + DZ, r=30.0, er=14.0)
Z_PAN_OUT = 67.0 + DZ                         # pan servo 3 mm lower: room for horn + flange under the bearings
Z_TILT = 117.0 + DZ
ZV = 142.0 + DZ                               # display centre height
# arms
SH = dict(y=14.1, z=62.0 + DZ)                # shoulder pitch axis (X)
DX = 3.3                                      # arm moved out to make room for the abduction joint
X_AB = 55.6                                   # abduction axis |X| (axis along Y through the shoulder point)
R_AB = 16.0                                   # upper-arm head radius around the abduction axis
L1, L2, LG = 46.0, 42.0, 72.0                 # shoulder->elbow, elbow->wrist, wrist->grip centre
AX_IN, AX_OUT = 37.6 + DX, 64.0 + DX          # upper-arm faces (|X|)
LEG_IN = (35.3 + DX, 37.3 + DX); LEG_OUT = (68.6 + DX, 71.2 + DX)
CUBE = 18.0

# ---------------------------------------------------------------- track path
def build_path(C):
    n = len(C); T = []
    for i in range(n):
        a, b = C[i], C[(i + 1) % n]
        dy, dz = b[0] - a[0], b[1] - a[1]; L = math.hypot(dy, dz); uy, uz = dy / L, dz / L
        c = (a[2] - b[2]) / L; s = math.sqrt(1 - c * c)
        ny, nz = c * uy - s * uz, c * uz + s * uy
        T.append(dict(n=(ny, nz), p=(a[0] + a[2] * ny, a[1] + a[2] * nz), q=(b[0] + b[2] * ny, b[1] + b[2] * nz)))
    segs = []; tot = 0.0
    for i in range(n):
        t = T[i]; ln = math.hypot(t['q'][0] - t['p'][0], t['q'][1] - t['p'][1])
        segs.append(dict(k='l', s0=tot, len=ln, p=t['p'], d=((t['q'][0] - t['p'][0]) / ln, (t['q'][1] - t['p'][1]) / ln))); tot += ln
        c = C[(i + 1) % n]; o = T[(i + 1) % n]
        a0 = math.atan2(t['n'][1], t['n'][0]); a1 = math.atan2(o['n'][1], o['n'][0]); da = (a0 - a1) % (2 * PI)
        segs.append(dict(k='a', s0=tot, len=c[2] * da, c=c, a0=a0)); tot += c[2] * da
    return dict(segs=segs, tot=tot)
def path_at(Pth, s):
    s %= Pth['tot']; g = Pth['segs'][-1]
    for x in Pth['segs']:
        if s < x['s0'] + x['len']: g = x; break
    u = s - g['s0']
    if g['k'] == 'l': return (g['p'][0] + g['d'][0] * u, g['p'][1] + g['d'][1] * u)
    a = g['a0'] - u / g['c'][2]; return (g['c'][0] + g['c'][2] * math.cos(a), g['c'][1] + g['c'][2] * math.sin(a))
def track_circles(yt): return [(-yt, ZT, RS), (yt, ZT, RS), (YB, WZ, RS), (-YB, WZ, RS)]
NL = round(build_path(track_circles(YB + 12.0))['tot'] / PITCH)   # top wheels 12 mm further out: same approach angle as v5
lo, hi = 42.0, 62.0
for _ in range(60):
    m = (lo + hi) / 2
    if build_path(track_circles(m))['tot'] < NL * PITCH: lo = m
    else: hi = m
YT = (lo + hi) / 2
PATH = build_path(track_circles(YT))
Y_REAR, Y_FRONT = -YB, YB                     # ground contact span
CORE['y'] = round(YT + 12.5, 1)               # room for the staggered motors + clamps
# ---------------------------------------------------------------- registry
PARTS = []
DENS = dict(PLA=1.24, PETG=1.27, TPU=1.21, acrylic=1.19)
FILL = dict(PLA=0.85, PETG=0.80, TPU=1.0, acrylic=1.0)
def add(name, wp, color, group="base", kind="buy", mat=None, mass=None, export=None, check=True, alpha=1.0, cable=False):
    vals = [v for v in wp.vals() if isinstance(v, cq.Shape)] if isinstance(wp, cq.Workplane) else [wp]
    sh = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    PARTS.append(dict(name=name, shape=sh, color=color, group=group, kind=kind, mat=mat, mass=mass,
                      export=export, check=check and not cable, alpha=alpha, cable=cable))
    return sh
C_BODY = (0.97, 0.94, 0.88); C_CORAL = (1.0, 0.47, 0.40); C_FRAME = (0.45, 0.47, 0.52); C_TRACK = (0.22, 0.23, 0.26)
C_PCB = (0.11, 0.21, 0.52); C_BLK = (0.08, 0.08, 0.10); C_METAL = (0.72, 0.74, 0.78); C_SERVO = (0.18, 0.37, 0.82)
C_CELL = (0.83, 0.27, 0.18); C_VISOR = (0.10, 0.11, 0.16); C_WHEEL = (0.74, 0.76, 0.80); C_WHITE = (0.98, 0.98, 0.98)
C_PINK = (1.0, 0.62, 0.66); C_SERVO2 = (0.10, 0.10, 0.12); C_MINT = (0.55, 0.85, 0.80)
C_FRAME = (0.30, 0.32, 0.36); C_FACE = (0.07, 0.07, 0.09); C_EYE = (0.75, 0.95, 1.0)
CABLE_COL = {"red": (0.85, 0.15, 0.12), "blk": (0.12, 0.12, 0.12), "yel": (0.95, 0.75, 0.15), "blu": (0.2, 0.45, 0.9), "wht": (0.9, 0.9, 0.9)}
CABLES = []
def cable(name, pts, r, col, group="base", conductors="", awg=26, mass_per_m=None):
    """cable bundle as a tube through waypoints (cylinders + spheres)."""
    w = None; L = 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        d = V(b[0] - a[0], b[1] - a[1], b[2] - a[2]); l = d.Length
        if l < 0.01: continue
        L += l
        seg = cyl(r, l, a, (d.x / l, d.y / l, d.z / l))
        w = seg if w is None else w.union(seg)
    for p in pts[1:-1]: w = w.union(sphere(r, p))
    m = (mass_per_m or (6.0 * r * r)) * L / 1000.0
    add(name, w, CABLE_COL[col], group=group, mass=m, cable=True)
    CABLES.append(dict(name=name, length_mm=round(L), conductors=conductors, awg=awg, group=group))

# ---------------------------------------------------------------- CORE CHASSIS (between the tracks: 4 cells, 2 motors, wheel axles)
mg = P['mg90s']
WHEELS = {"rt": (-YT, ZT), "ft": (YT, ZT), "fb": (YB, WZ), "rb": (-YB, WZ)}
DRIVE = {"L": "rt", "R": "ft"}               # staggered so the two N20 fit in a 38 mm wide core
FLOW_Y, FLOW_Z = 45.0, 22.0                  # PAA5100JE centre Y, board underside height (lens ~21 mm above the floor: range 15-35)
def core():
    x, y, z0, z1, w = CORE['x'], CORE['y'], CORE['z0'], CORE['z1'], CORE['w']
    c = rvbox(-x, x, -y, y, z0, z1, 11).cut(rvbox(-x + w, x - w, -y + w, y - w, z0 + w, z1 + 1, 4))
    c = fil(c, 1.5, "<Z")
    for s, nm in ((1, "L"), (-1, "R")):
        for k, (yy, zz) in WHEELS.items():
            if DRIVE[nm] == k:
                c = c.union(cylX(8.0, s * (x - w - 2.0), s * (x - w), yy, zz))                       # bearing boss
                c = c.cut(cylX(P['mr105'][1] / 2 + 0.05, s * (x - w - 2.1), s * (x + 1), yy, zz))     # MR105 seat
            else:
                c = c.union(cylX(6.0 if zz > 30 else 4.5, s * (x - w - 2.0), s * (x - w), yy, zz))
                if k == "fb": c = c.cut(slotX(s * (x - w - 2.1), s * (x + 1), (yy - 1.5, zz), (yy + 1.5, zz), 2.1))   # tensioner slot
                else: c = c.cut(cylX(2.1, s * (x - w - 2.1), s * (x + 1), yy, zz))
    c = c.cut(box(7.0, 16.7, 51, 59, z0 - 1, z0 + w + 1))                  # cliff sensor window (clear of the idler axle head)
    for px in (-16.5, 3.5):                                                 # 2 posts for the optical flow sensor (board 7 mm above the floor)
        c = c.union(cylZ(2.6, z0 + w - 0.1, FLOW_Z, px, FLOW_Y)).cut(cylZ(0.8, FLOW_Z - 5, FLOW_Z + 1, px, FLOW_Y))
    c = c.cut(rbox(-13.5, 0.5, FLOW_Y - 7.0, FLOW_Y + 7.0, z0 - 1, z0 + w + 1, 2.0))   # floor window under the lens
    c = c.cut(box(-12, -4, -y - 1, -y + w + 1, 18, 25))                    # power switch window
    c = c.cut(cylY(2.5, -y - 1, -y + w + 1, 8, 21))                        # USB-C charge port
    c = c.union(box(-(x - w), -(x - w) + 2, -36, 36, 51.5, 53.5)).union(box(x - w - 2, x - w, -36, 36, 51.5, 53.5))
    return c
add("core", core(), C_FRAME, kind="print", mat="PETG", export="core")
add("core_tray", box(-(CORE['x'] - CORE['w']) + 0.2, CORE['x'] - CORE['w'] - 0.2, -36, 36, 53.5, 55.0), C_FRAME, kind="print", mat="PETG", export="core_tray")
for tag, y0, y1 in (("front", BE['d'] / 2 + 0.1, CORE['y']), ("rear", -CORE['y'], -BE['d'] / 2 - 0.1)):
    lid = fil(box(-CORE['x'], CORE['x'], -CORE['y'], CORE['y'], CORE['z1'], CORE['z1'] + 3.0), 11, "|Z").intersect(box(-99, 99, y0, y1, 0, 200))
    add(f"core_lid_{tag}", fil(lid, 1.2, ">Z"), C_BODY, kind="print", mat="PETG", export="core_lid")
# cells 2S2P, lying along Y in a 2x2 stack, pushed back to balance the arms
CELL_Y = -6.0
for i, (xx, zz) in enumerate(((-9.35, 24.7), (9.35, 24.7), (-9.35, 43.3), (9.35, 43.3))):
    add(f"cell_{i}", cylY(P['cell_d'] / 2, CELL_Y - P['cell_l'] / 2, CELL_Y + P['cell_l'] / 2, xx, zz), C_CELL, mass=47.0)
add("foam_pad", box(-18, 18, CELL_Y - 33, CELL_Y + 33, CORE['z0'] + CORE['w'], CORE['z0'] + CORE['w'] + 0.5), (0.2, 0.2, 0.2), mass=0.5)
add("cell_strap", box(-18.8, 18.8, CELL_Y - 3, CELL_Y + 3, 52.6, 53.4), (0.2, 0.2, 0.2), mass=0.5, check=False)
# motors: N20 1:150 HP with encoder, gearbox face on the inner wall, shaft through an MR105 via a 3->5 mm coupler
for s, nm in ((1, "L"), (-1, "R")):
    yy, zz = WHEELS[DRIVE[nm]]
    gx, gw, gh = P['n20_gb']; face = s * (CORE['x'] - CORE['w'] - 2.0)
    m = box(face, face - s * gx, yy - gw / 2, yy + gw / 2, zz - gh / 2, zz + gh / 2)
    m = m.union(cylX(6, face - s * gx, face - s * (gx + 15), yy, zz).intersect(box(-40, 40, yy - 6, yy + 6, zz - 5, zz + 5)))
    m = m.union(cylX(6, face - s * (gx + 15), face - s * (gx + 23.5), yy, zz))   # Pololu drawing: OL max 32.5 with encoder
    add(f"motor_{nm}", m, C_METAL, mass=10.5)
    add(f"motor_clamp_{nm}", box(face - s * 1.0, face - s * (gx - 1.0), yy - 8, yy + 8, zz - gh / 2 - 2.5, zz - gh / 2).union(
        box(face - s * 1.0, face - s * (gx - 1.0), yy - 8, yy + 8, zz + gh / 2, zz + gh / 2 + 2.5)), C_FRAME, kind="print", mat="PETG")
    xb = s * (CORE['x'] - CORE['w'] - 1.95)
    add(f"bearing_mr105_{nm}", cylX(5.0, xb, xb + s * 4.0, yy, zz).cut(cylX(2.5, -99, 99, yy, zz)), C_METAL, mass=1.2)
    add(f"coupler_{nm}", cylX(2.5, face, s * (TX - 6), yy, zz), (0.8, 0.65, 0.3), mass=2.0, check=False)
board = lambda name, x0, x1, y0, y1, z0, z1, mass, col=C_PCB: add(name, box(x0, x1, y0, y1, z0, z1), col, mass=mass)
board("bms_2s_ip2326", -15.5, 15.5, -35, -15, 55.0, 58.0, 3.0)
board("tb6612", -10.15, 10.15, 14, 29.2, 55.0, 59.0, 1.5, (0.62, 0.17, 0.15))
board("buck_5v_logic_mp1584", -8.5, 8.5, -12, 10, 55.0, 59.0, 1.5, (0.30, 0.18, 0.50))
board("vl53l0x_cliff", 5.5, 18.2, 50, 60, CORE['z0'] + CORE['w'], CORE['z0'] + CORE['w'] + 3.0, 0.5, C_BLK)
add("optical_flow_paa5100je", box(-18.5, 5.5, FLOW_Y - 12.25, FLOW_Y + 12.25, FLOW_Z, FLOW_Z + 5.0).union(box(-9.0, -4.0, FLOW_Y - 2.5, FLOW_Y + 2.5, FLOW_Z - 1.5, FLOW_Z)), (0.25, 0.25, 0.28), mass=2.0)   # Pimoroni breakout 24 x 24.5 x 5, lens facing down
add("power_switch", box(-13, -3, -CORE['y'] + CORE['w'], -CORE['y'] + CORE['w'] + 6, 17, 26).union(box(-9, -7, -CORE['y'] - 1.5, -CORE['y'] + CORE['w'], 19.5, 23.5)), C_BLK, mass=1.2)

# ---------------------------------------------------------------- TRACK MODULES (exposed, 36 mm wide, 4 wheels each)
def wheel(drive, phase_deg):
    w = cylX(RIM_R, -TW / 2, -TW / 2 + 4, 0, 0).union(cylX(RIM_R, TW / 2 - 4, TW / 2, 0, 0))
    w = w.union(cylX(8.5, -TW / 2 + 4, TW / 2 - 4, 0, 0)).union(cylX(7.0, -1.75, 1.75, 0, 0))
    for k in range(NTEETH):
        a = math.radians(phase_deg) + k * 2 * PI / NTEETH
        w = w.union(box(-1.4, 1.4, -0.55, 0.55, 7.5, RS - 3.0).rotate((0, 0, 0), (1, 0, 0), math.degrees(a) - 90))
    if drive: w = w.cut(cylX(2.55, -TW / 2 - 1, TW / 2 + 1, 0, 0))         # on the 5 mm coupler (2 grub screws)
    else:
        w = w.cut(cylX(P['b624'][1] / 2 + 0.05, -TW / 2 - 1, -TW / 2 + P['b624'][2], 0, 0)).cut(cylX(P['b624'][1] / 2 + 0.05, TW / 2 - P['b624'][2], TW / 2 + 1, 0, 0))
        w = w.cut(cylX(2.6, -TW, TW, 0, 0))
    return w
def tooth_phase(wy, wz):
    """circular mean (modulo the tooth pitch) of all link joints wrapped on this wheel: teeth sit between the guide teeth all around."""
    step = 2 * PI / NTEETH; cs = sn = 0.0
    for i in range(NL):
        sy, sz = path_at(PATH, (i + 0.5) * PITCH)
        if abs(math.hypot(sy - wy, sz - wz) - RS) < 0.3:
            a = math.atan2(sz - wz, sy - wy) * NTEETH
            cs += math.cos(a); sn += math.sin(a)
    return math.degrees(math.atan2(sn, cs) / NTEETH) + 1.6    # the guide teeth sit on the link chords, slightly behind the joints
XI = CORE['x']                                                             # outer face of the core wall
for s, nm in ((1, "L"), (-1, "R")):
    for k, (wy, wz) in WHEELS.items():
        drive = DRIVE[nm] == k
        w = wheel(drive, tooth_phase(wy, wz))
        add(f"wheel_{nm}_{k}", w.translate((s * TX, wy, wz)), C_WHEEL, kind="print", mat="PETG",
            export=("sprocket" if drive else "idler") if s > 0 else None)
        cap = fil(cylX(7.5, s * (TX + TW / 2 + 0.05), s * (TX + TW / 2 + 5.0), wy, wz), 1.5).cut(cylX(4.2, s * (TX + TW / 2), s * (TX + TW / 2 + 3.8), wy, wz))
        add(f"hubcap_{nm}_{k}", cap, C_CORAL, kind="print", mat="PLA", export="hubcap" if (s > 0 and k == "fb") else None, check=False)
        if not drive:
            for xx in (TX - TW / 2, TX + TW / 2 - P['b624'][2]):
                add(f"b624_{nm}_{k}_{int(xx)}", cylX(6.5, s * xx, s * (xx + P['b624'][2]), wy, wz).cut(cylX(2.0, -99, 99, wy, wz)), C_METAL, mass=3.0)
            bolt = cylX(2.0, s * (XI - CORE['w'] - 2.0), s * (TX + TW / 2 + 3.2), wy, wz).union(cylX(3.5, s * (XI - CORE['w'] - 2.0), s * (XI - CORE['w'] - 4.8), wy, wz))
            bolt = bolt.union(cylX(3.6, s * (TX + TW / 2 + 0.1), s * (TX + TW / 2 + 3.3), wy, wz))
            add(f"axle_m4_{nm}_{k}", bolt, C_METAL, mass=3.5, check=False)
            add(f"spacer_{nm}_{k}", cylX(4.0, s * (XI + 0.05), s * (TX - TW / 2 - 0.05), wy, wz).cut(cylX(2.1, -99, 99, wy, wz)), C_WHITE, kind="print", mat="PETG", check=False)
def link_solid():
    L = PITCH
    l = box(-TW / 2, TW / 2, -L / 2 + 0.6, L / 2 - 0.6, -LINK_T / 2, LINK_T / 2)
    l = l.union(box(-TW / 2, TW / 2, -0.9, 0.9, LINK_T / 2, LINK_T / 2 + GROUSER_H))
    l = l.union(box(-2, 2, -1.0, 1.0, -LINK_T / 2 - GTOOTH_H, -LINK_T / 2))
    for x0 in (-TW / 2, -TW / 2 + 12.0, TW / 2 - 6.0):
        l = l.union(cylX(KNUCKLE_R, x0, x0 + 6.0, L / 2, 0))
    for x0 in (-TW / 2 + 6.3, TW / 2 - 17.7):
        l = l.union(cylX(KNUCKLE_R, x0, x0 + 5.4, -L / 2, 0))
    l = l.cut(cylX(0.95, -TW, TW, L / 2, 0)).cut(cylX(0.95, -TW, TW, -L / 2, 0))
    l = l.cut(box(-2.2, 2.2, L / 2 - 2.0, L / 2 + 2.0, -3, 3))
    return l
LINK = link_solid()
for s, nm in ((1, "L"), (-1, "R")):
    for i in range(NL):
        a = path_at(PATH, (i - 0.5) * PITCH); b = path_at(PATH, (i + 0.5) * PITCH)
        ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        add(f"link_{nm}_{i:02d}", LINK.rotate((0, 0, 0), (1, 0, 0), ang).translate((s * TX, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2)),
            C_TRACK, kind="print", mat="TPU", check=(i % 2 == 0))

# ---------------------------------------------------------------- BELLY (sits on the core, above the tracks)
Z_SPK = 50.0 + DZ; Z_TOF = 73.0 + DZ
SHB = dict(y0=SH['y'] - mg['W'] / 2, y1=SH['y'] + mg['W'] / 2, z1=SH['z'] + mg['out_off'])
SHB['z0'] = SHB['z1'] - mg['L']
SH_HOLES = ((SHB['z0'] + SHB['z1']) / 2 - mg['hole_pitch'] / 2, (SHB['z0'] + SHB['z1']) / 2 + mg['hole_pitch'] / 2)
SH_OUT = BE['w'] / 2 + 0.5
zb = Z_PAN_OUT - mg['top']; fl0 = zb + mg['fl_z']; DECK_Z = (fl0 + mg['fl_t'], fl0 + mg['fl_t'] + 2.5)
Z_BRG = BE['z1'] - 11.0                       # lower face of the two stacked 6800ZZ
GROM = (SH['y'] - 22.0, SH['z'] - 6.0)                                    # arm harness grommet (Y, Z)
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
    b = b.union(cylZ(13, Z_BRG - 0.6, z1 - 1, 0, 0)).cut(cylZ(P['b6800'][1] / 2 + 0.05, Z_BRG - 1, Z_BRG + 10.0, 0, 0)).cut(cylZ(5.6, Z_BRG, z1 + 1, 0, 0))   # 2x 6800ZZ stacked
    for s in (1, -1):
        b = b.cut(cylX(6.4, s * (w / 2 - 4), s * (w / 2 + 1), SH['y'], SH['z']))
        x_fl = s * (SH_OUT - (mg['top'] - mg['fl_z']))
        for hz in SH_HOLES:
            b = b.union(box(x_fl, s * (w / 2 - 0.5), SH['y'] - 2.0, SH['y'] + 2.0, hz - 1.6, hz + 2.0)).cut(cylX(0.9, x_fl - s, x_fl + s * 6, SH['y'], hz))
        b = b.union(box(s * 30.5, s * (w / 2 - 0.5), -2, 6.0, DECK_Z[0] - 2.5, DECK_Z[0]))
        b = b.cut(cylX(3.2, s * (w / 2 - 4), s * (w / 2 + 1), *GROM))
    return b
add("belly", belly(), C_BODY, kind="print", mat="PLA", export="belly")
add("belly_badge", cylY(14.5, BE['d'] / 2 - 0.05, BE['d'] / 2 + 1.2, 0, Z_SPK).cut(cylY(11.0, 0, 99, 0, Z_SPK)), C_CORAL, kind="print", mat="PLA", export="belly_badge")
add("neck_collar", fil(cylZ(9.0, BE['z1'] + 0.05, BE['z1'] + 3.0, 0, 0), 1.0).cut(cylZ(5.6, 0, 300, 0, 0)), C_CORAL, kind="print", mat="PLA", export="neck_collar")
YBK = -BE['d'] / 2 + P['wall'] + 3.0
board("bus_interface_2ch", -20.0, 20.0, YBK, YBK + 5, 80.0, 100.0, 5.0)      # 2 half-duplex channels (74HC126 + 74HC04) on a 40 x 20 protoboard
board("esp32s3_zero", -11.75, 11.75, YBK + 5.5, YBK + 9.5, 80.0, 98.0, 2.5, C_BLK)
XS = BE['w'] / 2 - P['wall'] - 2.0
board("reg_6v_A_d36v50f6", 3.0, 28.4, -18.0, -8.5, 69.5, 94.9, 7.0, (0.15, 0.45, 0.25))    # Pololu 6 V 5.5 A: bus A (STS3032), standing under the pan deck behind the neck servo
board("reg_6v_B_d36v50f6", -28.4, -3.0, -18.0, -8.5, 69.5, 94.9, 7.0, (0.15, 0.45, 0.25))  # bus B (SCS0009)
add("mpu6050", box(-31, -10.5, -8, 7.6, DECK_Z[1], DECK_Z[1] + 1.6), (0.30, 0.18, 0.50), mass=1.0)
add("max98357a", box(11.6, 31.0, 21.0, 24.0, 68.8, 86.6), (0.30, 0.18, 0.50), mass=1.2)
yfw = BE['d'] / 2 - P['wall']
add("vl53l0x_front", box(-6.35, 6.35, yfw - 3.2, yfw - 0.2, Z_TOF - 9.0, Z_TOF + 4.0), C_BLK, mass=0.6)
add("speaker_28mm", cylY(14.0, yfw - 5.0, yfw - 0.3, 0, Z_SPK), C_BLK, mass=3.5)
add("screws_inserts", box(-2.5, 2.5, -17, -9, 34 + DZ, 40 + DZ), (0.6, 0.6, 0.6), mass=18.0, check=False)

# ---------------------------------------------------------------- PAN (neck)
bxc = mg['L'] / 2 - mg['out_off']
def mg90s_vertical():
    sv = box(bxc - mg['L'] / 2, bxc + mg['L'] / 2, -mg['W'] / 2, mg['W'] / 2, zb, zb + mg['H'])
    sv = sv.union(box(bxc - mg['fl_span'] / 2, bxc + mg['fl_span'] / 2, -mg['W'] / 2, mg['W'] / 2, fl0, fl0 + mg['fl_t']))
    sv = sv.union(cylZ(5.9, zb + mg['H'], Z_PAN_OUT - 2, 0, 0)).union(cylZ(2.4, Z_PAN_OUT - 2, Z_PAN_OUT, 0, 0))
    for px in (bxc - mg['hole_pitch'] / 2, bxc + mg['hole_pitch'] / 2): sv = sv.cut(cylZ(1.0, zb, zb + 30, px, 0))
    return sv
add("servo_pan_sts3032", mg90s_vertical(), C_SERVO, mass=20.0)
deck = box(-(BE['w'] / 2 - P['wall'] - 0.1), BE['w'] / 2 - P['wall'] - 0.1, -8, 6.0, *DECK_Z)
deck = deck.cut(box(bxc - mg['L'] / 2 - 0.3, bxc + mg['L'] / 2 + 0.3, -mg['W'] / 2 - 0.3, mg['W'] / 2 + 0.3, 0, 300))
for px in (bxc - mg['hole_pitch'] / 2, bxc + mg['hole_pitch'] / 2): deck = deck.cut(cylZ(0.9, 0, 300, px, 0))
add("pan_deck", deck, C_FRAME, kind="print", mat="PETG", export="pan_deck")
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

# ---------------------------------------------------------------- HEAD (tilt) - structure only
YF = HE['yc'] + HE['d'] / 2
def head_shell():
    zc = HE['z0'] + HE['h'] / 2; t = P['head_wall']
    outer = profile_solid(HE['w'], HE['h'], HE['d'], HE['r'], HE['r'], HE['er']).translate((0, HE['yc'], zc))
    inner = profile_solid(HE['w'] - 2 * t, HE['h'] - 2 * t, HE['d'] - 2 * t, HE['r'] - t, HE['r'] - t, HE['er'] - t).translate((0, HE['yc'], zc))
    h = outer.cut(inner)
    win = cq.Workplane("XZ").sketch().rect(46.0, 32.0).vertices().fillet(3).finalize().extrude(-10).translate((0, YF - 5, ZV))
    h = h.cut(win)
    h = h.cut(cylY(3.6, YF - 8, YF + 2, 0, ZV + 24.0))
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
add("display_st7789_2in", box(-29, 29, yd0, yd1, ZV - 17.5, ZV + 17.5), C_BLK, group="tilt", mass=13.0)
add("xiao_esp32s3_sense", box(-10.5, 10.5, 5.0, 22.8, ZV + 20.0, ZV + 35.0), C_BLK, group="tilt", mass=7.0)   # 21 x 17.8 x 15 with the camera board
add("camera_ov3660", box(-4.25, 4.25, YF - 7.5, YF - 3.0, ZV + 19.8, ZV + 28.2).union(cylY(3.4, YF - 3.0, YF - 0.6, 0, ZV + 24.0)), C_BLK, group="tilt", mass=0.6)
add("antenna_ufl", box(-8, 8, -20, -19, ZV + 10, ZV + 16), (0.6, 0.5, 0.2), group="tilt", mass=0.5, check=False)
bez = cq.Workplane("XZ").sketch().rect(66.0, 45.0).vertices().fillet(10).finalize().extrude(-1.2).translate((0, YF - 0.05, ZV))
bez = bez.cut(cq.Workplane("XZ").sketch().rect(46.0, 32.0).vertices().fillet(3).finalize().extrude(-3).translate((0, YF - 1, ZV)))
add("face_bezel", bez, C_FACE, group="tilt", kind="print", mat="PLA", export="face_bezel")
for s in (1, -1):                                                         # eyes and smile are drawn on the display
    add(f"eye_{'L' if s > 0 else 'R'}", ellipseY(5.6, 7.4, yd1, yd1 + 0.3, s * 11.0, ZV + 2), C_EYE, group="tilt", check=False)
    add(f"eye_glint_{'L' if s > 0 else 'R'}", ellipseY(1.6, 1.6, yd1 + 0.3, yd1 + 0.45, s * 11.0 - 1.8, ZV + 5.0), C_WHITE, group="tilt", check=False)
add("smile", cylY(4.0, yd1, yd1 + 0.3, 0, ZV - 8).cut(cylY(2.8, yd1 - 1, yd1 + 1, 0, ZV - 8)).cut(box(-6, 6, yd1 - 1, yd1 + 1, ZV - 8, ZV)), C_EYE, group="tilt", check=False)
for s, nm in ((1, "L"), (-1, "R")):
    xw = s * HE['w'] / 2
    add(f"ear_{nm}", fil(cylX(10.0, xw - s * 3.0, xw + s * 4.0, HE['yc'], ZV), 1.5).cut(cylX(4.0, xw + s * 2.5, xw + s * 5.0, HE['yc'], ZV)), C_CORAL, group="tilt", kind="print", mat="PLA", export="ear" if s > 0 else None)
add("antenna", cylZ(1.5, HE['z0'] + HE['h'] - 3, HE['z0'] + HE['h'] + 12, 0, -4).union(sphere(4.0, (0, -4, HE['z0'] + HE['h'] + 15))), C_CORAL, group="tilt", kind="print", mat="PLA")

# ---------------------------------------------------------------- ARMS: shoulder pitch, shoulder abduction, elbow, wrist pitch, wrist roll, gripper
E_Z = SH['z'] - L1; W_Z = E_Z - L2
FA_OUT = AX_OUT                               # forearm as wide as the upper arm: SCS0009 is 28.3 mm tall with the spline
LEGW_IN = LEG_IN; LEGW_OUT = LEG_OUT          # wrist fork legs
XR = 48.0 + DX                                # wrist-roll axis |X| and gripper centre
FA_R = 13.6                                   # forearm half-depth: the SCS0009 flange ends sit 12.2 from the wrist axis
Z_RO = W_Z - 45.4                             # roll output face (the SCS0009 stands on it, base under the fork bridge)
es = P['es']
ES_TOP = es['H'] + es['hump_h']               # SCS0009 base -> output face
ES_EXT = (es['fl_span'] - es['L']) / 2        # flange overhang at each end
ES_HOLE = es['hp'] / 2                        # flange holes +- from the body centre (official drawing: 28.4 mm)
# gripper: SCS0009 with its shaft ON the pivot of finger A (direct drive), finger B on an M2 through-pin, sector gears
HX_O, HX_I = 17.4, 16.0                       # hand outer / inner half-width (X, around XR)
HY_O, HY_I = 14.4, 13.0                       # hand outer / inner half-depth (Y)
FY = 6.0                                      # finger pivots at SH.y +- FY (gear pitch radius 6, module 1, 12 teeth)
F_Z = Z_RO - 2.8 - 0.2 - (es['L'] - es['out_off'] + ES_EXT)   # pivot height: servo flange touches the hand roof
FP = (HX_I - 0.3, HX_I - 3.3)                 # finger plane |X - XR| (on the inner side of the hand)
LG = W_Z - (F_Z - 12.0)
H_BOT = F_Z - 11.0                            # bottom of the hand side cheeks (below the lower servo tab)
PIV_R = 2.5                                   # printed pivot stubs (elbow, wrist inner side)
def es_servo_x(s, xb, d, yc, zc_out, along):
    """SCS0009, output axis along X at (yc, zc_out): base face at |X| = xb, output face at xb + d * ES_TOP."""
    X = lambda t: s * (xb + d * t)
    za = zc_out - along * es['out_off']; zb = zc_out + along * (es['L'] - es['out_off'])
    sv = box(X(0), X(es['H']), yc - es['W'] / 2, yc + es['W'] / 2, za, zb)
    sv = sv.union(box(X(es['H'] - 0.01), X(ES_TOP), yc - es['W'] / 2, yc + es['W'] / 2, za, za + along * es['hump_l']))   # gear hump on the output end
    sv = sv.union(box(X(es['fl_h']), X(es['fl_h'] + es['fl_t']), yc - es['W'] / 2, yc + es['W'] / 2, za - along * ES_EXT, zb + along * ES_EXT))
    sv = sv.union(cylX(2.0, X(ES_TOP - 0.01), X(ES_TOP + es['spl']), yc, zc_out))
    zm = (za + zb) / 2
    for hz in (zm - ES_HOLE, zm + ES_HOLE): sv = sv.cut(cylX(0.9, X(es['fl_h'] - 1), X(es['fl_h'] + 3), yc, hz))
    return sv
ARM_WALL, ARM_FR = 1.2, 5.0                   # arm shell wall (3 perimeters) and outer edge radius (inner edge follows it)
def capsule(s, x0, x1, ztop, zbot, r, hollow=ARM_WALL):
    o = fil(slotX(s * x0, s * x1, (SH['y'], ztop), (SH['y'], zbot), r), ARM_FR, "|Y or |Z")
    if hollow: o = o.cut(fil(slotX(s * (x0 + hollow), s * (x1 - hollow), (SH['y'], ztop), (SH['y'], zbot), r - hollow), ARM_FR - hollow, "|Y or |Z"))
    return o
def legs(s, zc, z_to, r, inner, outer, r_in=PIV_R + 0.2):
    """fork legs; the inner leg turns on a printed stub (hole r_in), the outer leg is screwed to the servo horn."""
    l = None
    for (a, b) in (inner, outer):
        x = slotX(s * a, s * b, (SH['y'], zc), (SH['y'], z_to), r)
        l = x if l is None else l.union(x)
    l = l.cut(cylX(r_in, s * (inner[0] - 1), s * (inner[1] + 1), SH['y'], zc))
    l = l.cut(cylX(1.1, s * (outer[0] - 1), s * (outer[1] + 1), SH['y'], zc))
    for dy in (-5.0, 5.0): l = l.cut(cylX(0.8, s * (outer[0] - 1), s * (outer[1] + 1), SH['y'] + dy, zc))   # 2 horn screws
    return l
def pivot_hw(nm, s, x_face, x_leg_out, zc, group):
    """printed stub on the parent's inner face + M2 screw with a washer that bears on the stub (the leg turns on the stub)."""
    add(f"pivot_washer_{nm}", cylX(4.0, s * (x_leg_out - 0.1), s * (x_leg_out - 0.6), SH['y'], zc).cut(cylX(1.1, -99, 99, SH['y'], zc)), C_METAL, group=group, mass=0.1, check=False)
    add(f"pivot_screw_m2_{nm}", cylX(1.9, s * (x_leg_out - 0.65), s * (x_leg_out - 2.0), SH['y'], zc).union(cylX(1.0, s * (x_leg_out - 0.6), s * (x_face + 2.2), SH['y'], zc)), C_METAL, group=group, mass=0.3, check=False)
def stub(s, x_face, x_leg_out, zc):
    return cylX(PIV_R, s * (x_face + 1.0), s * (x_leg_out - 0.1), SH['y'], zc).cut(cylX(0.8, s * (x_face + 2.2), s * (x_leg_out - 1), SH['y'], zc))
def tab_x(x0, x1, y0, y1, z0, z1, hy, hz, env):
    """servo mounting tab (screw along X), clipped to the part envelope; returns (solid, hole)."""
    t = box(x0, x1, y0, y1, z0, z1).intersect(env)
    return t, cylX(0.8, x0 - 6 * (1 if x1 > x0 else -1), x1 + 0.5 * (1 if x1 > x0 else -1), hy, hz)
ARM_JOINTS = {}
for s, nm in ((1, "L"), (-1, "R")):
    G = {k: f"{k}{nm}" for k in ("sh", "ab", "el", "wr", "ro", "ga", "gb")}
    # shoulder servo in the belly
    xo = s * SH_OUT
    sv = box(xo - s * mg['top'], xo - s * (mg['top'] - mg['H']), SHB['y0'], SHB['y1'], SHB['z0'], SHB['z1'])
    xfl = xo - s * (mg['top'] - mg['fl_z'])
    sv = sv.union(box(xfl, xfl - s * mg['fl_t'], SHB['y0'], SHB['y1'], SHB['z0'] - (mg['fl_span'] - mg['L']) / 2, SHB['z1'] + (mg['fl_span'] - mg['L']) / 2))
    sv = sv.union(cylX(5.9, xo - s * (mg['top'] - mg['H']), xo - s * 2.0, SH['y'], SH['z'])).union(cylX(2.4, xo - s * 2.0, xo, SH['y'], SH['z']))
    for hz in SH_HOLES: sv = sv.cut(cylX(1.0, -99, 99, SH['y'], hz))
    add(f"servo_shoulder_{nm}", sv, C_SERVO2, mass=20.0)
    # MG90S horn on the shoulder spline: hub over the spline, disc outside the belly wall; the bracket is screwed on it
    add(f"shoulder_horn_{nm}", cylX(3.6, s * (SH_OUT - 2.0), s * (SH_OUT + 1.1), SH['y'], SH['z']).union(cylX(7.0, s * (BE['w'] / 2 + 0.2), s * (SH_OUT + 1.1), SH['y'], SH['z'])), C_WHITE, group=G['sh'], mass=0.5, check=False)
    # shoulder bracket (sh): plate on the pitch horn + two ears carrying the abduction axis (along Y)
    YH = 13.5; ytip = SH['y'] + YH + 4.0; yb_ = ytip - mg['top']
    yfe0 = ytip + 1.5; yfe1 = yfe0 + 2.5; yre1 = SH['y'] - YH - 0.6; yre0 = yre1 - 2.5
    xp0, xp1 = SH_OUT + 1.2, X_AB - R_AB - 0.3
    br = box(s * xp0, s * xp1, yre0, yfe1, SH['z'] - 9, SH['z'] + 9)
    for (y0, y1) in ((yre0, yre1), (yfe0, yfe1)):
        br = br.union(box(s * xp0, s * X_AB, y0, y1, SH['z'] - 9, SH['z'] + 9)).union(cylY(9.0, y0, y1, s * X_AB, SH['z']))
    br = br.cut(cylY(1.6, yre0 - 1, yre1 + 1, s * X_AB, SH['z']))
    for dz in (-5.5, 5.5): br = br.cut(cylY(1.0, yfe0 - 1, yfe1 + 1, s * X_AB, SH['z'] + dz))
    for hz in (-6.0, 6.0): br = br.cut(cylX(1.0, s * (xp0 - 1), s * (xp1 + 1), SH['y'], SH['z'] + hz))
    br = br.cut(cylX(1.6, s * (xp0 - 1), s * (xp1 + 1), SH['y'], SH['z']))           # access to the horn centre screw
    def sector(r0, r1, a0, a1, y0, y1):
        pts = [(s * X_AB, SH['z'])] + [(s * X_AB + s * 40 * math.cos(math.radians(a)), SH['z'] + 40 * math.sin(math.radians(a))) for a in range(a0, a1 + 1, 10)]
        wedge = cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))
        return cylY(r1, y0, y1, s * X_AB, SH['z']).cut(cylY(r0, y0 - 1, y1 + 1, s * X_AB, SH['z'])).intersect(wedge)
    add(f"shoulder_bracket_{nm}", br, C_FRAME, group=G['sh'], kind="print", mat="PETG", export="shoulder_bracket" if s > 0 else None)
    add(f"abd_horn_{nm}", cylY(7.0, ytip - 1.45, yfe0 - 0.05, s * X_AB, SH['z']), C_WHITE, group=G['sh'], mass=0.3, check=False)
    add(f"abd_pin_{nm}", cylY(1.5, yre0, SH['y'] - YH + 2.0, s * X_AB, SH['z']).union(cylY(2.8, yre0 - 2.0, yre0, s * X_AB, SH['z'])), C_METAL, group=G['sh'], mass=0.8, check=False)
    # abduction MG90S inside the upper-arm head, output along +Y on the abduction axis
    xa0, xa1 = s * (X_AB - mg['W'] / 2), s * (X_AB + mg['W'] / 2)
    za1 = SH['z'] + mg['out_off']; za0 = za1 - mg['L']; ext_ = (mg['fl_span'] - mg['L']) / 2
    asv = box(xa0, xa1, yb_, yb_ + mg['H'], za0, za1)
    yfl = yb_ + mg['fl_z']
    asv = asv.union(box(xa0, xa1, yfl, yfl + mg['fl_t'], za0 - ext_, za1 + ext_))
    asv = asv.union(cylY(5.9, yb_ + mg['H'], ytip - 2.0, s * X_AB, SH['z'])).union(cylY(2.4, ytip - 2.0, ytip, s * X_AB, SH['z']))
    zfc = (za0 + za1) / 2
    for hz in (zfc - mg['hole_pitch'] / 2, zfc + mg['hole_pitch'] / 2): asv = asv.cut(cylY(1.0, yfl - 1, yfl + 4, s * X_AB, hz))
    add(f"servo_abd_sts3032_{nm}", asv, C_SERVO2, group=G['ab'], mass=20.0)
    # upper arm (ab): round head around the abduction axis + shell with the elbow MG90S
    def ua_solid(o):
        top = cylY(R_AB - o, SH['y'] - YH + o, SH['y'] + YH - o, s * X_AB, SH['z'])
        low = slotX(s * (AX_IN + o), s * (AX_OUT - o), (SH['y'], SH['z']), (SH['y'], E_Z), YH - o).intersect(box(-99, 99, -99, 99, -99, SH['z']))
        return top.union(low)
    ua_env = ua_solid(0)
    ua = fil(ua_env, 3.0).cut(fil(ua_solid(ARM_WALL), 3.0 - ARM_WALL))
    ua = ua.cut(cylY(6.2, SH['y'] + YH - 3, SH['y'] + YH + 1, s * X_AB, SH['z']))
    ua = ua.union(cylY(4.0, SH['y'] - YH + 0.5, SH['y'] - YH + 2.0, s * X_AB, SH['z'])).cut(cylY(1.6, SH['y'] - YH - 1, SH['y'] - YH + 2.5, s * X_AB, SH['z']))
    ua = ua.cut(cylX(6.2, s * (AX_OUT - 2), s * (AX_OUT + 1), SH['y'], E_Z))
    holes = []
    for hz in (zfc - mg['hole_pitch'] / 2, zfc + mg['hole_pitch'] / 2):            # abduction servo tabs (screws along Y, on its flange)
        t = box(s * (AX_IN - 1), s * (AX_OUT + 1), yfl - 4.0, yfl, hz - 2.3, hz + 2.3).intersect(ua_env)
        ua = ua.union(t); holes.append(cylY(0.8, yfl - 5, yfl + 0.5, s * X_AB, hz))
    x_in = AX_IN + 1.45
    xfe = x_in + mg['fl_z']; zec = E_Z - mg['out_off'] + mg['L'] / 2
    for hz in (zec - mg['hole_pitch'] / 2, zec + mg['hole_pitch'] / 2):            # elbow servo tabs: screw on the seam joins the halves
        t, h = tab_x(s * (xfe - 4.5), s * xfe, SH['y'] - 13, SH['y'] + 13, hz - 2.3, hz + 2.3, SH['y'], hz, ua_env)
        ua = ua.union(t); holes.append(h)
    XB, ZB = s * (X_AB + 9.5), SH['z'] + 7.5                                       # through-bolt joining the halves (head and nut recessed)
    ua = ua.union(cylY(3.2, SH['y'] - YH + 0.5, SH['y'] + YH - 0.5, XB, ZB).intersect(ua_env))
    holes += [cylY(1.1, -99, 99, XB, ZB), cylY(2.1, SH['y'] - YH - 1, SH['y'] - YH + 1.6, XB, ZB), cylY(2.4, SH['y'] + YH - 1.6, SH['y'] + YH + 1, XB, ZB)]
    ua = ua.union(stub(s, AX_IN - 1.0, LEG_IN[0], E_Z))                             # elbow inner pivot
    for h in holes: ua = ua.cut(h)
    add(f"upper_arm_{nm}", ua, C_BODY, group=G['ab'], kind="print", mat="PLA", export="upper_arm" if s > 0 else None)
    add(f"bolt_m2_ua_{nm}", cylY(1.0, SH['y'] - YH + 1.6, SH['y'] + YH - 1.6, XB, ZB).union(cylY(1.9, SH['y'] - YH + 0.1, SH['y'] - YH + 1.6, XB, ZB)).union(cylY(2.2, SH['y'] + YH - 1.6, SH['y'] + YH - 0.1, XB, ZB)), C_METAL, group=G['ab'], mass=0.5, check=False)
    pivot_hw(f"elbow_{nm}", s, AX_IN - 1.0, LEG_IN[0], E_Z, G['ab'])
    esv = box(s * x_in, s * (x_in + mg['H']), SH['y'] - mg['W'] / 2, SH['y'] + mg['W'] / 2, E_Z - mg['out_off'], E_Z - mg['out_off'] + mg['L'])
    esv = esv.union(box(s * xfe, s * (xfe + mg['fl_t']), SH['y'] - mg['W'] / 2, SH['y'] + mg['W'] / 2, E_Z - mg['out_off'] - 4.0, E_Z - mg['out_off'] + mg['L'] + 4.0))
    esv = esv.union(cylX(5.9, s * (x_in + mg['H']), s * (x_in + mg['top'] - 2), SH['y'], E_Z)).union(cylX(2.4, s * (x_in + mg['top'] - 2), s * (x_in + mg['top']), SH['y'], E_Z))
    for hz in (zec - mg['hole_pitch'] / 2, zec + mg['hole_pitch'] / 2): esv = esv.cut(cylX(1.0, s * (xfe - 1), s * (xfe + 4), SH['y'], hz))
    add(f"servo_elbow_sts3032_{nm}", esv, C_SERVO2, group=G['ab'], mass=20.0)
    # forearm (el): fork around the elbow + narrower shell with the wrist ES9051
    fa_env = capsule(s, AX_IN, FA_OUT, E_Z - 16.0 - FA_R, W_Z, FA_R, hollow=0)
    fa = legs(s, E_Z, E_Z - 17.0, 8.0, LEG_IN, LEG_OUT).union(box(s * LEG_IN[0], s * LEG_OUT[1], SH['y'] - 8, SH['y'] + 8, E_Z - 16.0, E_Z - 18.6))
    fa = fa.union(capsule(s, AX_IN, FA_OUT, E_Z - 16.0 - FA_R, W_Z, FA_R))
    fa = fa.cut(box(s * (FA_OUT - 2), s * (FA_OUT + 1), SH['y'] - 6.4, SH['y'] + 6.4, W_Z - es['out_off'] - 0.4, W_Z - es['out_off'] + es['hump_l'] + 0.4))   # window: SCS0009 gear hump + horn
    x0w = AX_IN + 1.45; xfw = x0w + es['fl_h']; zwc = W_Z - es['out_off'] + es['L'] / 2
    holes = []
    for hz in (zwc - ES_HOLE, zwc + ES_HOLE):                                       # wrist servo tabs (seam screws)
        t, h = tab_x(s * (xfw - 4.0), s * xfw, SH['y'] - 11, SH['y'] + 11, hz - 1.9, hz + 1.9, SH['y'], hz, fa_env)
        fa = fa.union(t); holes.append(h)
    fa = fa.union(stub(s, AX_IN - 1.0, LEGW_IN[0], W_Z))                            # wrist inner pivot
    for h in holes: fa = fa.cut(h)
    add(f"forearm_{nm}", fa, C_BODY, group=G['el'], kind="print", mat="PLA", export="forearm" if s > 0 else None)
    pivot_hw(f"wrist_{nm}", s, AX_IN - 1.0, LEGW_IN[0], W_Z, G['el'])
    add(f"elbow_horn_{nm}", cylX(7.5, s * (x_in + mg['top'] + 0.05), s * (LEG_OUT[0] - 0.05), SH['y'], E_Z).cut(cylX(2.0, -99, 99, SH['y'], E_Z)), C_WHITE, group=G['el'], mass=0.4, check=False)
    wsv = es_servo_x(s, x0w, +1, SH['y'], W_Z, +1)
    add(f"servo_wrist_{nm}", wsv, C_SERVO2, group=G['el'], mass=13.0)
    # wrist block (wr): fork around the wrist + housing of the roll servo (axis along the hand)
    wb = legs(s, W_Z, W_Z - 14.2, 7.5, LEGW_IN, LEGW_OUT).union(box(s * LEGW_IN[0], s * LEGW_OUT[1], SH['y'] - 7.5, SH['y'] + 7.5, W_Z - 14.2, W_Z - 16.7))
    hs_env = rbox(s * 38.9, s * 75.0, SH['y'] - 8.4, SH['y'] + 8.4, W_Z - 15.2, Z_RO + 0.2, 2.5)
    pocket = rbox(s * 40.3, s * 73.6, SH['y'] - 7.0, SH['y'] + 7.0, W_Z - 16.6, Z_RO + 1.6, 1.5)
    hs = hs_env.cut(pocket).cut(cylZ(2.8, Z_RO - 1, Z_RO + 2, s * XR, SH['y']))
    wb = wb.union(hs).cut(pocket)
    zro = Z_RO + es['spl']; zrb = zro + ES_TOP; zrf = zrb - es['fl_h']                 # roll servo: output face, base, flange top
    xr0 = XR - es['out_off']; xr1 = xr0 + es['L']; xrc = (xr0 + xr1) / 2
    holes = []
    for hx in (xrc - ES_HOLE, xrc + ES_HOLE):                                       # roll servo tabs (screws along Z, on the seam)
        x0_, x1_ = (40.0, hx + 1.9) if hx < XR else (hx - 1.9, 73.8)
        t = box(s * x0_, s * x1_, SH['y'] - 5.6, SH['y'] + 7.0, zrf, zrf + 4.0).intersect(hs_env)
        wb = wb.union(t); holes.append(cylZ(0.8, zrf - 0.5, zrf + 6, s * hx, SH['y']))
    wb = wb.cut(cylY(1.6, SH['y'] - 9.4, SH['y'] - 6.5, s * (XR + 8.0), Z_RO + 6.0))   # grip servo cable enters here
    for h in holes: wb = wb.cut(h)
    add(f"wrist_block_{nm}", wb, C_BODY, group=G['wr'], kind="print", mat="PLA", export="wrist_block" if s > 0 else None)
    xt = x0w + ES_TOP
    add(f"wrist_horn_{nm}", cylX(5.0, s * (xt + es['spl'] + 0.05), s * (LEGW_OUT[0] - 0.05), SH['y'], W_Z).union(cylX(3.7, s * (xt + 0.1), s * (xt + es['spl'] + 1.0), SH['y'], W_Z)).cut(cylX(1.0, -99, 99, SH['y'], W_Z)), C_WHITE, group=G['wr'], mass=0.3, check=False)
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
cable("cable_power_rails", [(-11, -46.5, 27), (-15, -36.5, 40), (-15, -36.5, 56), (-15, -27, 64), (-27, -20, 74)], 1.3, "blk", conductors="interruttore -> 2× D36V50F6, MP1584 logica, TB6612 VM", awg=20)
cable("cable_servo_rail", [(27, -12, 70), (24, -18, 72), (12, -21.5, 76)], 1.2, "red", conductors="6 V (2× D36V50F6) -> bus A e bus B", awg=20)
cable("cable_motor_L", [(-12.5, -YT, ZT + 7.5), (-8, -36.5, 58), (-6, 12, 58), (-4, 16, 57)], 1.1, "yel", conductors="M+ M- 3V3 GND A B", awg=26)
cable("cable_motor_R", [(12.5, YT, ZT + 7.5), (8, 36.5, 58), (6, 28, 57)], 1.1, "yel", conductors="M+ M- 3V3 GND A B", awg=26)
cable("cable_core_to_belly", [(-2, 22, 59.5), (-2, 22, 68), (-14, 0, 75), (-14, -23, 80)], 1.3, "blu", conductors="I2C, PWM/DIR motori, encoder, ToF cliff, SPI flusso ottico", awg=28)
for s, nm in ((1, "L"), (-1, "R")):
    cable(f"cable_arm_base_{nm}", [(s * 15, -24.5, 80), (s * 25, -14, 88), (s * 30, GROM[0], GROM[1]), (s * (BE['w'] / 2 + 1.0), GROM[0], GROM[1])], 1.5, "blu",
          conductors="bus A (spalla, apertura, gomito) + bus B (polso, rotazione, pinza): 2× (V+ GND DATA)", awg=24)
    cable(f"cable_arm_loop_{nm}", [(s * 36.2, GROM[0], GROM[1]), (s * 40, GROM[0] + 2, SH['z'] - 14), (s * (X_AB - 7), SH['y'] - 14.5, SH['z'] - 14)], 1.5, "blu", group=f"sh{nm}",
          conductors="anello di servizio spalla", awg=26)
    cable(f"cable_arm_upper_{nm}", [(s * (AX_IN + 3.0), SH['y'] - 9.5, SH['z'] - 14), (s * (AX_IN + 3.0), SH['y'] - 9.5, E_Z + 23)], 1.3, "blu", group=f"ab{nm}", conductors="bus A e bus B (6 fili)", awg=24)
    cable(f"cable_arm_fore_{nm}", [(s * (39.6 + DX), SH['y'] - 7.6, E_Z - 20), (s * (39.6 + DX), SH['y'] - 7.6, W_Z + 17)], 1.1, "blu", group=f"el{nm}", conductors="bus B (V+ GND DATA)", awg=24)
    cable(f"cable_hand_{nm}", [(s * (XR + 12.0), SH['y'] + FY, F_Z + 18.8), (s * (XR + 8.0), SH['y'] - 2.0, Z_RO - 4.3), (s * (XR + 8.0), SH['y'] - HY_O - 0.8, Z_RO - 4.3)], 0.6, "blu", group=f"ro{nm}", conductors="bus B -> servo pinza", awg=28)
    cable(f"cable_hand_loop_{nm}", [(s * (XR + 8.0), SH['y'] - 6.4, Z_RO + 6.0), (s * (XR + 8.0), SH['y'] - 9.6, Z_RO + 6.0), (s * (XR + 8.0), SH['y'] - 16.0, Z_RO + 3.0), (s * (XR + 8.0), SH['y'] - 16.0, Z_RO + 0.7)], 0.6, "blu", group=f"wr{nm}", conductors="anello bus B (rotazione ±90°)", awg=28)
    cable(f"cable_arm_wrist_{nm}", [(s * 46.5, SH['y'] - 6.6, W_Z - 18), (s * 46.5, SH['y'] - 6.6, Z_RO + 3)], 0.35, "blu", group=f"wr{nm}", conductors="bus B polso -> rotazione", awg=28)
cable("cable_neck_base", [(-12, -23, 105), (-6, -14, 103), (-1, 6.5, 73.5 + DZ)], 1.6, "wht", conductors="5V 6V GND GND TX RX PWM-tilt", awg=28)
cable("cable_neck_tube", [(0, 0, Z_PAN_OUT + 7.5), (0, 0, TUBE_TOP - 0.5)], 1.7, "wht", group="pan", conductors="7 fili Ø0.9 mm nel tubo Ø8", awg=28)
cable("cable_head", [(0, -3, Z_TILT + 6), (0, -12, ZV - 4), (0, -6, ZV + 22), (0, 4, ZV + 23.8)], 1.4, "wht", group="tilt", conductors="alimentazione + UART + tilt", awg=28)
cable("cable_display", [(-6, 8, ZV + 23.8), (-14, 20, ZV + 18), (-14, yd0 - 1.5, ZV + 15)], 1.0, "blk", group="tilt", conductors="SPI display (8)", awg=30)
print(f"model built: {len(PARTS)} solids, {time.time() - t0:.1f}s", flush=True)

# ---------------------------------------------------------------- split closed shells into assemblable pieces
def split_part(name, val, tags, axis="y"):
    """split a part by the plane Y = val (or X = val) into (< val, > val) pieces named <base>_<tag>[_side]."""
    idx = next(i for i, p in enumerate(PARTS) if p['name'] == name)
    p = PARTS.pop(idx)
    base, side = (name[:-2], name[-1]) if name[-2:] in ("_L", "_R") else (name, "")
    halves = (box(-999, 999, -999, val, -999, 999), box(-999, 999, val, 999, -999, 999)) if axis == "y" else (box(-999, val, -999, 999, -999, 999), box(val, 999, -999, 999, -999, 999))
    for tag, half in zip(tags, halves):
        vs = [v for v in cq.Workplane().add(p['shape']).intersect(half).vals() if isinstance(v, cq.Shape)]
        q = dict(p); q['shape'] = vs[0] if len(vs) == 1 else cq.Compound.makeCompound(vs)
        q['name'] = f"{base}_{tag}" + (f"_{side}" if side else "")
        PARTS.insert(idx, q); idx += 1
split_part("belly", -24.0, ("back", "main"))                 # removable back cover carries the bus interface + ESP32
split_part("head_shell", -24.0, ("back", "main"))            # removable back cover of the head
for nm, s in (("L", 1), ("R", -1)):                          # hand: body + removable inner cheek (cover)
    split_part(f"hand_{nm}", s * (XR - HX_I + 1.05), ("cover", "body") if s > 0 else ("body", "cover"), axis="x")
for nm in ("L", "R"):
    for base in ("upper_arm", "forearm", "wrist_block", "hand"):
        split_part(f"{base}_{nm}", SH['y'], ("hb", "hf")) if base != "hand" else None     # clamshell halves, servo axes lie in the split plane
CHIRAL = ("shoulder_bracket", "upper_arm", "forearm", "wrist_block", "hand")
def stl_key(p):
    n = p['name']; t = n.split('_')
    side = 'L' if 'L' in t else ('R' if 'R' in t else '')
    if n.startswith('link_'): return 'track_link'
    if n.startswith('wheel_'): return 'sprocket' if t[2] == DRIVE[side] else 'idler'
    t = [x for x in t if x not in ('L', 'R', 'rt', 'ft', 'fb', 'rb') and not x.isdigit()]
    if t[:2] in (['core', 'lid'], ['tilt', 'post']): t = t[:2]
    k = '_'.join(t)
    if side and any(k.startswith(c) for c in CHIRAL): k += '_sx' if side == 'L' else '_dx'
    return k
seen = set()
for p in PARTS:
    p['export'] = None
    if p['kind'] != 'print': continue
    p['stl'] = stl_key(p)
    if p['stl'] not in seen: p['export'] = p['stl']; seen.add(p['stl'])
print(f"assembly pieces: {len(PARTS)} solids, {len(seen)} different printed parts", flush=True)

# ---------------------------------------------------------------- joints
JOINTS = {"pan": ("base", (0, 0, Z_PAN_OUT), (0, 0, 1)), "tilt": ("pan", (0, 0, Z_TILT), (1, 0, 0))}
for nm, s in (("L", 1), ("R", -1)):
    J = ARM_JOINTS[nm]
    JOINTS[J['sh']] = ("base", (0, SH['y'], SH['z']), (1, 0, 0))
    JOINTS[J['ab']] = (J['sh'], (s * X_AB, SH['y'], SH['z']), (0, -s, 0))     # + = arm opens outwards
    JOINTS[J['el']] = (J['ab'], (0, SH['y'], E_Z), (1, 0, 0))
    JOINTS[J['wr']] = (J['el'], (0, SH['y'], W_Z), (1, 0, 0))
    JOINTS[J['ro']] = (J['wr'], (s * XR, SH['y'], Z_RO), (0, 0, 1))
    JOINTS[J['ga']] = (J['ro'], (0, SH['y'] + FY, F_Z), (1, 0, 0))
    JOINTS[J['gb']] = (J['ro'], (0, SH['y'] - FY, F_Z), (1, 0, 0))
def jloc(j, ang):
    par, p, ax = JOINTS[j]
    return Loc(V(*p)) * Loc(V(0, 0, 0), V(*ax), ang) * Loc(V(-p[0], -p[1], -p[2]))
def world_loc(group, pose):
    if group == "base": return Loc()
    return world_loc(JOINTS[group][0], pose) * jloc(group, pose.get(group, 0))
def posed(pose): return [(p, p['shape'].moved(world_loc(p['group'], pose))) for p in PARTS]

# ---------------------------------------------------------------- arm kinematics + pose search (2D, conservative keep-outs)
LIM = dict(sh=(-10, 170), ab=(-5, 95), el=(-100, 100), wr=(-95, 95), ro=(-90, 90), g=(0, 45))
def fk(a1, a2, a3):
    r = math.radians
    E = (SH['y'] + L1 * math.sin(r(a1)), SH['z'] - L1 * math.cos(r(a1)))
    W = (E[0] + L2 * math.sin(r(a1 + a2)), E[1] - L2 * math.cos(r(a1 + a2)))
    G = (W[0] + LG * math.sin(r(a1 + a2 + a3)), W[1] - LG * math.cos(r(a1 + a2 + a3)))
    return E, W, G
RE = RS + LINK_T / 2 + GROUSER_H + 0.5
HAND_R = HY_O + 0.6                           # hand half-depth in the arm plane
TQ = [(-YT, ZT), (YT, ZT), (YB, WZ), (-YB, WZ)]
def track_dist(y, z):
    """distance from the track envelope in the Y-Z plane (negative inside)."""
    inside = WZ <= z <= ZT and abs(y) <= YB + (YT - YB) * (z - WZ) / (ZT - WZ)
    d = 1e9
    for (ay, az), (by, bz) in zip(TQ, TQ[1:] + TQ[:1]):
        dy, dz = by - ay, bz - az; t = max(0, min(1, ((y - ay) * dy + (z - az) * dz) / (dy * dy + dz * dz)))
        d = min(d, math.hypot(y - ay - t * dy, z - az - t * dz))
    return -1 if inside else d - RE
def seg_pts(a, b, n=12): return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
def clear2d(a1, a2, a3, margin=2.0):
    S = (SH['y'], SH['z']); E, W, G = fk(a1, a2, a3)
    for (a, b, r) in ((S, E, R_AB), (E, W, FA_R), (W, G, HAND_R)):
        for (y, z) in seg_pts(a, b):
            rr = r + margin
            if r != HAND_R and z - rr < 1.0: return False                                       # ground (links)
            if HE['yc'] - HE['d'] / 2 - rr < y < YF + 1.0 + rr and z + rr > HE['z0']: return False   # head (and ears)
            if track_dist(y, z) < rr: return False                                            # track modules
    tip = (G[0] + 8.5 * math.sin(math.radians(a1 + a2 + a3)), G[1] - 8.5 * math.cos(math.radians(a1 + a2 + a3)))
    if tip[1] < 1.0 or W[1] - HAND_R < 1.0: return False                                       # fingertips / wrist above the floor
    return True
def ik2(yw, zw):
    dy, dz = yw - SH['y'], zw - SH['z']; d = math.hypot(dy, dz)
    c2 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1: return []
    q2 = math.degrees(math.acos(c2)); phi = math.degrees(math.atan2(dy, -dz))
    beta = math.degrees(math.atan2(L2 * math.sin(math.radians(q2)), L1 + L2 * math.cos(math.radians(q2))))
    return [(phi + beta, -q2), (phi - beta, q2)]
def ok_lim(a1, a2, a3): return LIM['sh'][0] <= a1 <= LIM['sh'][1] and LIM['el'][0] <= a2 <= LIM['el'][1] and LIM['wr'][0] <= a3 <= LIM['wr'][1]
def solve(gy, gz, gabs):
    W = (gy - LG * math.sin(math.radians(gabs)), gz + LG * math.cos(math.radians(gabs)))
    for a1, a2 in ik2(*W):
        a3 = gabs - a1 - a2
        if ok_lim(a1, a2, a3) and clear2d(a1, a2, a3): return (round(a1, 2), round(a2, 2), round(a3, 2))
    return None
def search(gz, gabs_list, y_from, y_to):
    for gy in [y_from + 0.5 * k for k in range(int((y_to - y_from) * 2))]:
        for ga in gabs_list:
            r = solve(gy, gz, ga)
            if r: return gy, ga, r
    return None
PAD_IN = FY - 4.6
GRIP_CUBE = math.degrees(math.asin((CUBE / 2 - PAD_IN + 0.3) / 17.0))
pick = search(CUBE / 2 + 3.5, [0, 5, 10, 15, 20, 25, 30, 35, 40], 50, 170)
show = search(ZV + 2, [180, 170, 160, 150], 55, 160)
rest = None
for a1 in range(0, 140, 2):
    for a2 in range(-110, 111, 2):
        a3 = 172 - a1 - a2
        if ok_lim(a1, a2, a3) and clear2d(a1, a2, a3, 3.0):
            E, W, G = fk(a1, a2, a3)
            sc = max(W[0], G[0])
            if rest is None or sc < rest[0]: rest = (sc, (a1, a2, a3))
REST = rest[1]
print("pick", pick, "show", show, "rest", REST, flush=True)
def arm_pose(a1, a2, a3, g, ro=0.0, side=("L", "R"), ab=0.0):
    out = {}
    for nm in side:
        J = ARM_JOINTS[nm]
        out.update({J['sh']: a1, J['ab']: ab, J['el']: a2, J['wr']: a3, J['ro']: ro if nm == "L" else -ro, J['ga']: g, J['gb']: -g})
    return out
WAVE = (120, 45, 0)
assert clear2d(*WAVE, 1.0), "wave pose not clear"
UP = (110, 40, 0)
POSES = {
    "riposo": dict(pan=0, tilt=0, **arm_pose(*REST, 8)),
    "presa": dict(pan=0, tilt=-35, **arm_pose(*pick[2], GRIP_CUBE)),
    "presa_ruotata": dict(pan=0, tilt=-35, **arm_pose(*pick[2], GRIP_CUBE, 90)),
    "mostra": dict(pan=0, tilt=-10, **arm_pose(*show[2], GRIP_CUBE, 45)),
    "saluta": dict(pan=25, tilt=12, **arm_pose(*REST, 8, 0, ("L",)), **arm_pose(*WAVE, 30, 45, ("R",))),
    "saluta2": dict(pan=25, tilt=12, **arm_pose(*REST, 8, 0, ("L",)), **arm_pose(*WAVE, 30, -45, ("R",))),
    "braccia_su": dict(pan=0, tilt=10, **arm_pose(*UP, 45)),
    "braccia_aperte": dict(pan=0, tilt=10, **arm_pose(0, 0, 0, 20, 0, ("L", "R"), 85)),
    "abbraccio": dict(pan=0, tilt=-10, **arm_pose(80, 0, 0, 10, 0, ("L", "R"), 35)),
    "testa_su": dict(pan=90, tilt=20, **arm_pose(*REST, 8)),
    "testa_giu": dict(pan=-90, tilt=-30, **arm_pose(*REST, 8)),
}

# ---------------------------------------------------------------- checks
def bb_overlap(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin)
ALLOWED = [("belly_back", "belly_main"), ("head_shell_back", "head_shell_main"), ("finger_a", "finger_b"), ("motor_clamp", "motor_"), ("bearing_mr105", "core"), ("ear_", "head_shell"), ("antenna", "head_shell"), ("face_bezel", "head_shell"), ("neck_collar", "belly"), ("belly_badge", "belly")]
def allowed(a, b):
    for x, y in ALLOWED:
        if (a.startswith(x) and b.startswith(y)) or (b.startswith(x) and a.startswith(y)): return True
    return False
def mass_of(p):
    if p['kind'] == 'print': return p['shape'].Volume() / 1000 * DENS[p['mat']] * FILL[p['mat']]
    return p['mass'] or 0.0
GLB_ONLY = bool(os.environ.get('GLB_ONLY'))
rp = os.path.join(OUT, 'report.json')
if GLB_ONLY:
    report = json.load(open(rp, encoding='utf-8')) if os.path.exists(rp) else {}
else:
    report = dict(params=dict(NL=NL, yt=round(YT, 2), L1=L1, L2=L2, LG=round(LG, 1)))
    def interferences(pose, tag, moving_only):
        items = [(p, s) for p, s in posed(pose) if p['check']]
        res = []
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                (pa, a), (pb, b) = items[i], items[j]
                if moving_only:
                    if pa['group'] == pb['group']: continue
                    if pa['name'].startswith('link_') or pb['name'].startswith('link_'): continue
                if pa['name'].startswith('link_') and pb['name'].startswith('link_'): continue
                if allowed(pa['name'], pb['name']) or not bb_overlap(a, b): continue
                try: v = a.intersect(b).Volume()
                except Exception: v = -1
                if v > 0.5 or v < 0: res.append(dict(pose=tag, a=pa['name'], b=pb['name'], vol=round(v, 2)))
        return res
    inter = []; t1 = time.time()
    for k, (tag, pz) in enumerate(POSES.items()):
        r = interferences(pz, tag, k > 0); inter += r
        print(f"  interference {tag}: {len(r)} ({time.time() - t1:.0f}s)", flush=True)
    report['interferences'] = inter
    ground = {}
    for tag, pz in POSES.items():
        low = min(((p['name'], s.BoundingBox().zmin) for p, s in posed(pz) if not p['name'].startswith('link_')), key=lambda kv: kv[1])
        ground[tag] = [low[0], round(low[1], 1)]
    report['ground'] = ground
    parts_m = []
    for p in PARTS:
        m = mass_of(p)
        if m <= 0: continue
        c = p['shape'].Center()
        parts_m.append(dict(n=p['name'], g=p['group'], m=round(m, 2), c=[round(c.x, 2), round(c.y, 2), round(c.z, 2)]))
    report['parts'] = parts_m
    M = sum(x['m'] for x in parts_m)
    def cog(pose, extra=None):
        acc = V(0, 0, 0); mt = M
        for x in parts_m:
            acc = acc + cq.Vertex.makeVertex(*x['c']).moved(world_loc(x['g'], pose)).Center() * x['m']
        if extra: acc = acc + V(*extra[0]) * extra[1]; mt += extra[1]
        return acc * (1 / mt)
    sup = dict(x=TX + TW / 2, y_rear=Y_REAR, y_front=round(Y_FRONT, 2))
    def tip(c):
        return dict(cog=[round(c.x, 1), round(c.y, 1), round(c.z, 1)], forward=round(math.degrees(math.atan2(sup['y_front'] - c.y, c.z)), 1),
                    backward=round(math.degrees(math.atan2(c.y - sup['y_rear'], c.z)), 1), side=round(math.degrees(math.atan2(sup['x'] - abs(c.x), c.z)), 1))
    stab = {}
    for tag in ("riposo", "presa", "mostra", "braccia_su", "braccia_aperte"):
        stab[tag] = tip(cog(POSES[tag]))
        if tag in ("presa", "mostra"):
            E, W, G = fk(*[POSES[tag][ARM_JOINTS['L'][k]] for k in ('sh', 'el', 'wr')])
            stab[tag + "_2x50g"] = tip(cog(POSES[tag], ((0, G[0], G[1]), 100)))
    groups = {}
    ARMG = set(g for J in ARM_JOINTS.values() for g in J.values())
    for x in parts_m:
        k = x['n'].split('_')[0]
        if x['g'] in ARMG or x['n'].startswith('servo_shoulder'): k = 'arms'
        if x['n'].startswith('cable'): k = 'cable'
        if x['n'].startswith('cell'): k = 'cell'
        groups[k] = groups.get(k, 0) + x['m']
    report['mass'] = dict(total=round(M, 1), breakdown=sorted([[k, round(v, 1)] for k, v in groups.items()], key=lambda kv: -kv[1]))
    report['stability'] = dict(support=sup, poses=stab)
    J = ARM_JOINTS["L"]
    apm = [x for x in parts_m if x['g'] in J.values()]
    piv_z = dict(sh=SH['z'], ab=SH['z'], el=E_Z, wr=W_Z)
    down = {"sh": set(J.values()), "ab": set(J.values()) - {J['sh']}, "el": set(J.values()) - {J['sh'], J['ab']}, "wr": {J['wr'], J['ro'], J['ga'], J['gb']}}
    def torque(joint, obj):
        t = sum(x['m'] * (piv_z[joint] - x['c'][2]) for x in apm if x['g'] in down[joint])
        return (t + obj * (piv_z[joint] - (W_Z - LG))) / 10000.0
    servo_t = dict(sh=4.5, ab=4.5, el=4.5, wr=2.3)       # stall: STS3032 4.5, SCS0009 2.3 kg*cm (6 V)
    tq = {j: dict(empty=round(torque(j, 0), 3), g50=round(torque(j, 50), 3), servo=servo_t[j],
                  margin50=round(servo_t[j] / torque(j, 50), 1),
                  max_obj_2x=round(((servo_t[j] / 2) - torque(j, 0)) * 10000 / (piv_z[j] - (W_Z - LG)), 0)) for j in ("sh", "ab", "el", "wr")}
    grip_force = 2.3 / 1.7 * 9.81                         # SCS0009 stall on a 17 mm jaw
    report['arm'] = dict(dof=6, L1=L1, L2=L2, LG=round(LG, 1), reach=round(L1 + L2 + LG, 1), arm_mass_g=round(sum(x['m'] for x in apm), 1), torques=tq,
                         roll_torque_kgcm="< 0.05 (oggetto centrato)", grip_force_N=round(grip_force, 2),
                         grip_open_mm=round(2 * (PAD_IN + 19 * math.sin(math.radians(45))), 1), grip_cube_deg=round(GRIP_CUBE, 1),
                         pick=dict(y=pick[0], grip_abs=pick[1], joints=pick[2]), show=dict(y=show[0], grip_abs=show[1], joints=show[2]),
                         rest=REST, limits=LIM)
    rpm = 180.0; MOT_T = 0.6; Wt = M / 1000 * 9.81; Lc = Y_FRONT - Y_REAR; Bt = 2 * TX
    F_track = 0.6 * Wt * Lc / 1000 / 4 / (Bt / 1000) + 0.05 * Wt / 2
    report['drive'] = dict(rpm=rpm, speed_mm_s=round(rpm / 60 * 2 * PI * RS, 0), track_links=NL, wheelbase=round(Lc, 1), track_gauge=Bt,
                           pivot_turn_torque_per_motor_kgcm=round(F_track * RS / 1000 / 9.81 * 100, 3), n20_rated_torque_kgcm=MOT_T, motor="N20 1:150 HP 6 V con encoder (stallo ≈2.4 kg·cm)", track_width=TW, track_height=round(ZT + RS + LINK_T / 2 + GROUSER_H, 1),
                           track_length=round(2 * (YT + RS + LINK_T / 2 + GROUSER_H), 1), obstacle_mm=round(WZ + (ZT - WZ) * 0.6, 0), core_clearance=CORE['z0'], gap=GAP,
                           slope_max_deg=round(math.degrees(math.asin(min(1, 2 * MOT_T * 9.81 / 100 / (RS / 1000) / Wt * 0.8))), 0))
    loads = dict(xiao_wifi_cam=(260, 380), esp32_body=(60, 120), display=(25, 30), motors=(2 * 120, 2 * 450),
                 servos_14=(340, 5200), leds_audio=(60, 400), sensors=(35, 45))
    avg_W = sum(v[0] for v in loads.values()) * 5 / 1000 / 0.88
    report['power'] = dict(pack="2S2P 18650 3000 mAh (7.2 V, 6000 mAh)", pack_Wh=round(2 * 2 * 3.6 * 3.0, 1), avg_W=round(avg_W, 2),
                           peak_A_5V6V=round(sum(v[1] for v in loads.values()) / 1000, 1), hours=round(2 * 2 * 3.6 * 3.0 * 0.9 / avg_W, 1),
                           rails=dict(logic="MP1584 a 5 V", servo="2× Pololu D36V50F6 a 6 V: bus A (STS3032) e bus B (SCS0009), 5.5 A ciascuno", motors="TB6612 da batteria diretta (7.4 V)"), loads=loads)
    report['cables'] = CABLES
    print("checks done", f"{time.time() - t0:.0f}s", flush=True)

# ---------------------------------------------------------------- BOM (bought parts)
# (component, qty, where, approx unit price EUR at low-cost online sellers 2026, real size, holes/interface, status, model part prefix)
BOM = [
 ("Cella 18650 3000 mAh", 4, "pacco 2S2P nel telaio", 2.5, "Ø18.4 × 65.2 mm, 47 g", "linguette a nichel saldate a punti", "standard", "cell_"),
 ("BMS/caricatore 2S IP2326 15 W USB-C", 1, "ripiano telaio", 2.0, "≈ 31 × 20 × 5 mm", "piazzole B+ BM B-, uscita", "dimensioni variano per venditore: misurare", "bms_"),
 ("Interruttore a slitta SS-12F15", 1, "retro telaio", 0.2, "≈ 10 × 6 × 5 mm", "2 fori M2 a 15 mm", "da misurare", "power_switch"),
 ("Modulo MP1584EN", 1, "logica a 5 V (telaio)", 0.6, "22 × 17 × 4 mm", "piazzole IN+ IN- OUT+ OUT-; 3 A max, 1.8 A continui", "verificato", "buck_"),
 ("Regolatore Pololu D36V50F6 (6 V 5.5 A)", 2, "pancia, uno per bus", 22.0, "25.4 × 25.4 × 9.5 mm, 7 g", "3 fori M2", "verificato (Pololu)", "reg_6v"),
 ("Motoriduttore N20 1:150 6 V con encoder", 2, "telaio", 5.5, "riduttore 10 × 12 × 9 mm, lungh. totale max 32.5 mm, albero D Ø3 × 10", "2 fori M1.6 a 9 mm sul frontale", "verificato (disegno Pololu)", "motor_L"),
 ("Driver TB6612FNG", 1, "ripiano telaio", 1.5, "20.3 × 15.2 mm", "passo 2.54", "verificato (Pololu)", "tb6612"),
 ("Giunto rigido 3 → 5 mm", 2, "albero motore → pignone", 0.8, "Ø10 (taglio a Ø5 nel modello) × 15 mm", "2 grani M3", "da scegliere: diametro esterno 5 mm", "coupler_"),
 ("Cuscinetto MR105ZZ", 2, "parete telaio", 0.4, "5 × 10 × 4 mm", "ISO", "standard", "bearing_mr105"),
 ("Cuscinetto 624ZZ", 12, "ruote folli", 0.25, "4 × 13 × 5 mm", "ISO", "standard", "b624_"),
 ("Vite M4 × 50 + dado autobloccante", 6, "assi ruote folli", 0.2, "", "", "standard", "axle_m4"),
 ("Cuscinetto 6800ZZ", 2, "collo", 0.5, "10 × 19 × 5 mm", "ISO", "standard", "bearing_6800"),
 ("Tubo alluminio 10 × 8 mm", 1, "collo, 55 mm", 1.5, "Ø10 / Ø8", "", "standard", "neck_tube"),
 ("Cuscinetto 683ZZ", 1, "perno tilt", 0.3, "3 × 7 × 3 mm", "ISO", "standard", "bearing_683"),
 ("Squadretta in alluminio per STS3032", 2, "pan e tilt", 1.5, "disco Ø18–20", "denti come lo scanalato dell'STS3032", "da verificare sul servo", "pan_horn"),
 ("Vite a spalla M3 × 8 / spina Ø3", 2, "perni apertura spalla", 0.2, "", "", "standard", "abd_pin"),
 ("Vite M3 × 14 + inserto a caldo M3", 1, "perno tilt (6 mm nel blocco a T)", 0.15, "", "gira nel 683ZZ", "standard", "tilt_pin"),
 ("Grano M3 × 4", 2, "tubo collo: flangia e blocco a T", 0.05, "", "", "standard", "neck_tblock"),
 ("Vite M2 × 6 + rondella M2 larga", 4, "perni interni gomito e polso", 0.05, "rondella Ø8", "vite nel perno stampato Ø5 (la forcella gira sul perno)", "standard", "pivot_"),
 ("Vite M2 × 35 + dado M2", 4, "mano: perno dito B + chiusura coperchio", 0.1, "dado incassato", "", "standard", "bolt_m2x35"),
 ("Vite M2 × 25 + dado M2", 2, "chiusura delle due metà del braccio", 0.08, "testa e dado incassati", "", "standard", "bolt_m2_ua"),
 ("Filamento 1.75 mm (spezzoni da 36 mm)", 2 * NL, "perni dei cingoli", 0.0, "", "", "standard", "link_"),
 ("Servo seriale Feetech STS3032", 8, "collo, testa, 2 spalle, 2 aperture, 2 gomiti", 15.0, "23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V", "bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello", "misure da distributore: verificare alette e fori", "servo_shoulder"),
 ("Servo seriale Feetech SCS0009", 6, "2 polsi, 2 rotazioni, 2 pinze", 9.0, "23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo", "fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione", "verificato (STEP ufficiale SC09)", "servo_wrist"),
 ("Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori)", 1, "coperchio pancia", 2.0, "40 × 20 mm", "2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus A STS, bus B SCS", "schema Feetech/Waveshare", "bus_interface"),
 ("ESP32-S3 Zero (Waveshare)", 1, "coperchio pancia", 4.5, "23.5 × 18 mm (24.8 con USB-C)", "bordi castellati, niente fori", "verificato", "esp32s3"),
 ("XIAO ESP32S3 Sense", 1, "testa", 14.0, "21 × 17.8 × 15 mm con scheda camera", "camera su flat", "verificato", "xiao"),
 ("Display 2.0\" ST7789 240×320", 1, "faccia", 3.5, "58 × 35 mm, area attiva 40.8 × 30.6", "SPI, connettore PH2.0; 4 fori M2 (da misurare)", "verificato", "display"),
 ("IMU MPU6050 (GY-521)", 1, "piastra collo", 1.2, "≈ 20.5 × 15.5 mm", "2 fori Ø3", "verificato", "mpu6050"),
 ("Sensore di flusso ottico PAA5100JE (Pimoroni, versione near)", 1, "sotto il telaio, davanti alle batterie", 20.0, "24 × 24.5 × 5 mm", "SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine", "verificato (Pimoroni); posizione della lente da controllare sul pezzo", "optical_flow"),
 ("ToF VL53L0X", 2, "frontale e anti-caduta", 1.3, "13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU)", "2 fori M2", "verificato", "vl53l0x"),
 ("Ampli I2S MAX98357A", 1, "pancia", 1.5, "19.4 × 17.8 × 3 mm", "", "verificato", "max98357a"),
 ("Altoparlante 28 mm 8 Ω 1 W", 1, "pancia", 0.8, "Ø28 × 5 mm", "", "standard", "speaker"),
 ("Inserti a caldo M2/M2.5/M3 + viti", 60, "", 0.05, "", "", "standard", "screws"),
 ("Cavo siliconico + connettori JST/Dupont", 1, "vedi tabella cablaggio", 4.0, "", "", "", "cable_"),
 ("Filamento: PLA crema e corallo, PLA nero, PETG grigio, TPU 95A", 1, "circa 650 g", 12.0, "", "", "", ""),
]
report['bom_buy'] = BOM
report['cost_eur'] = round(sum(r[1] * r[3] for r in BOM), 0)
PNOTE = {"core": "PETG, 4 pareti, 30% gyroid, fondo sul piatto", "core_tray": "PETG, piatto", "core_lid": "PETG o PLA crema, faccia sopra in basso",
         "motor_clamp": "PETG 100%", "spacer": "PETG 100%", "sprocket": "PETG 50%, di fianco", "idler": "PETG 50%, di fianco", "track_link": "TPU 95A, 4 pareti, a lotti da 25",
         "hubcap": "PLA corallo", "belly_main": "PLA crema, apertura dietro sul piatto, supporti", "belly_back": "PLA crema, faccia esterna sul piatto",
         "belly_badge": "PLA corallo", "neck_collar": "PLA corallo", "pan_deck": "PETG", "neck_coupler": "PETG 100%", "neck_tblock": "PETG 100%",
         "head_shell_main": "PLA crema, apertura dietro sul piatto, supporti", "head_shell_back": "PLA crema", "face_bezel": "PLA nero, piatto", "ear": "PLA corallo",
         "antenna": "PLA corallo", "tilt_post": "PLA", "finger_a": "PETG 100%, di piatto (ingranaggio a settore)", "finger_b": "PETG 100%, di piatto (ingranaggio a settore)", "finger_pad_a": "TPU", "finger_pad_b": "TPU"}
def pnote(k):
    for c in CHIRAL:
        if k.startswith("hand_spacer"): return "PLA 100%, in piedi"
        if k.startswith("hand_cover"): return "PLA, faccia esterna sul piatto"
        if k.startswith(c): return "PETG 50%" if c == "shoulder_bracket" else "PLA, piano di taglio sul piatto, 4 pareti 25%"
    return PNOTE.get(k, "")
cat = {}
for p in PARTS:
    if p['kind'] != 'print': continue
    c = cat.setdefault(p['stl'], dict(stl=p['stl'], qty=0, mat=p['mat'], g=round(mass_of(p), 1), part=p['name'], note=pnote(p['stl'])))
    c['qty'] += 1
report['print_parts'] = sorted(cat.values(), key=lambda c: c['stl'])
STEPS = [
 ("Telaio e batteria", ["core", "foam_pad", "cell_", "cell_strap", "power_switch", "cable_battery", "cable_switch"],
  "Inserti a caldo M3 nel telaio. Il pacco 2S2P va saldato a punti con nastro di nichel o comprato già fatto: mai saldare a stagno sulle celle. Isola con carta fish e termorestringente, appoggia sulla schiuma e blocca con la fascetta. Interruttore nella finestra posteriore.", "4 inserti M3, fascetta, nastro nichel"),
 ("Motori", ["bearing_mr105", "motor_L", "motor_R", "motor_clamp", "coupler_", "cable_motor"],
  "Pressa gli MR105 nelle sedi della parete. Fissa ogni N20 con 2 viti M1.6 nei fori del frontale (interasse 9 mm), poi la staffa a ponte con 2 M2. Il giunto 3→5 mm entra nel cuscinetto: il grano va sul piatto dell'albero a D. Sinistro dietro, destro davanti.", "4 viti M1.6×4, 4 viti M2×8"),
 ("Ripiano schede del telaio", ["core_tray", "bms_", "tb6612", "buck_5v", "vl53l0x_cliff", "optical_flow", "cable_core"],
  "Prima di collegare qualunque cosa regola l'MP1584 della logica a 5.0 V con il multimetro. BMS: B-, BM (punto centrale), B+. Batteria → BMS → interruttore → linee. TB6612 con VM dalla batteria. Il ToF anti-caduta guarda in basso dalla finestra davanti a destra; il sensore di flusso ottico si avvita a faccia in giù sulle due colonnine davanti alle batterie, con la lente sopra la finestra del fondo (se la lente non è centrata, sposta la finestra prima di stampare). Il firmware confronta il suo spostamento con gli encoder: se i cingoli girano e il pavimento non si muove, il robot sta slittando o è incastrato.", "4 viti M2×6"),
 ("Ruote e cingoli", ["wheel_", "b624_", "axle_m4", "spacer_", "hubcap_", "link_"],
  f"Ogni ruota folle ha 2 cuscinetti 624: vite M4×50 da dentro il telaio, distanziale, ruota, dado autobloccante. Le ruote motrici vanno sul giunto da 5 mm con 2 grani. Unisci {NL} maglie per lato con spezzoni di filamento da 36 mm (scalda le punte per ribattere). La ruota folle in basso davanti scorre nell'asola: tirala per tendere il cingolo. Coprimozzi a pressione.", f"6 viti M4×50, 6 dadi, 4 grani M3, {2 * NL} perni"),
 ("Coperchi del telaio", ["core_lid"], "Coprono davanti e dietro le zone dei motori. Due viti M2 ciascuno.", "4 viti M2×8"),
 ("Pancia", ["belly_main", "belly_badge", "servo_shoulder", "servo_pan", "pan_deck", "mpu6050", "speaker", "max98357a", "vl53l0x_front", "reg_6v", "bearing_6800", "cable_power", "cable_servo", "cable_neck_base", "screws"],
  "I due regolatori Pololu da 6 V vanno sulle pareti laterali con 3 viti M2: A alimenta il bus STS3032, B il bus SCS0009. Servo spalle con 2 viti M2 nei pilastrini. Servo collo verticale sulla piastra, IMU sopra. I due 6800 entrano dall'alto nella torretta, uno sopra l'altro. Altoparlante con un filo di colla a caldo dietro la griglia. La pancia si avvita sul telaio con 4 M3.", "8 viti M2×8, 4 viti M3×10"),
 ("Coperchio posteriore della pancia", ["belly_back", "bus_interface", "esp32s3", "cable_arm_base"],
  "Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sopra su distanziali più alti. Due canali half-duplex: UART1 → bus A (STS3032), UART2 → bus B (SCS0009); ogni bus prende il suo 6 V. Fai uscire i fasci delle braccia dai passacavi ai lati: per braccio bastano 6 fili (2 bus × V+ GND DATA).", "4 distanziali M2.5, 4 viti M2.5"),
 ("Collo", ["pan_horn", "neck_coupler", "neck_tube", "neck_collar", "neck_tblock", "tilt_horn", "tilt_pin", "cable_neck_tube"],
  "Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.", "2 viti M2×6, 2 grani M3×4, 1 inserto M3"),
 ("Testa", ["head_shell_main", "servo_tilt", "tilt_post", "display", "face_bezel", "eye_", "smile", "xiao", "camera", "antenna_ufl", "bearing_683", "ear_", "antenna", "cable_head", "cable_display", "head_shell_back"],
  "Display e cornice dal davanti, XIAO dietro il display con la camera nel foro sopra. Servo tilt sui due pilastrini, squadretta sul blocco a T con 2 viti M2 nella parte piena in alto. Dal lato opposto la vite M3×14 passa nel 683 della torretta e si avvita per 6 mm nell'inserto del blocco a T. Orecchie e antennina incollate. Chiudi con il coperchio posteriore, 4 viti M2.", "6 viti M2×8"),
 ("Pinze e polsi", ["hand_", "servo_grip", "grip_horn", "finger_", "bolt_m2x35", "cable_hand", "wrist_block", "servo_roll", "roll_horn", "wrist_horn"],
  "Pinza: il servo pinza entra nel corpo mano dal lato aperto e si avvita con 2 viti M2 sulle due linguette (alto e barra sotto). Centra il servo, chiudi le dita, poi infila il dito A sull'albero: la squadretta a un braccio sta incassata nel dito, fissala con la vite centrale. Il dito B gira sulla vite M2×35 con il distanziale; i settori dentati devono ingranare con le dita chiuse. Chiudi il coperchio interno (il perno corto entra nel foro del dito A) con le due viti M2×35 (dadi incassati). Il servo di rotazione entra nel blocco polso con l'uscita in basso, 2 viti M2 sulle linguette (sono sulla giunzione: tengono anche le due metà). La mano si avvita alla squadretta di rotazione con 2 viti M2 + la vite centrale. Il cavo del bus esce di lato dalla mano e rientra nel polso: lascia un'asola che permetta ±90°.", "per lato: 2 viti M2×35 + dadi, 6 viti M2×6, squadrette dei servo"),
 ("Avambracci e braccia", ["forearm_", "servo_wrist", "elbow_horn", "upper_arm_", "servo_elbow", "servo_abd", "pivot_", "bolt_m2_ua", "cable_arm_fore", "cable_arm_wrist", "cable_arm_upper"],
  "Ogni servo nel braccio si avvita con 2 viti M2 sulle sue linguette. Quelle del gomito e del polso stanno sulla giunzione tra le due metà, quindi le chiudono. Avambraccio: servo polso, poi la forcella del polso: la gamba esterna si avvita sulla squadretta (2 viti M2), la gamba interna gira sul perno stampato Ø5 ed è trattenuta da vite M2×6 e rondella larga. Braccio: STS3032 del gomito in basso, STS3032 dell'apertura in alto con l'uscita in avanti, chiudi le metà con la vite M2×25 (testa e dado incassati). La forcella del gomito si monta come quella del polso. Centra i servo prima di avvitare le squadrette. I servo sono collegati in catena: il cavo a 3 fili passa da un servo al successivo lungo il lato interno.", "per lato: 8 viti M2×6, 4 viti M2 per le squadrette, 2 viti M2×6 + rondelle, 1 vite M2×25 + dado"),
 ("Spalle e montaggio braccia", ["shoulder_horn", "shoulder_bracket", "abd_", "cable_arm_loop"],
  "Centra il servo spalla, monta la sua squadretta e avvita la staffa sulla squadretta con 2 viti M2 (il foro centrale serve per la vite della squadretta). Davanti prende la squadretta del servo di apertura, dietro il perno M3 nella boccola. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.", "per lato: 4 viti M2×8, 1 vite a spalla M3"),
 ("Cablaggio e prima accensione", [],
  "Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus A (STS3032): 1 collo, 2 testa, 3–5 braccio sinistro (spalla, apertura, gomito), 6–8 destro. Bus B (SCS0009): 11–13 sinistro (polso, rotazione, pinza), 14–16 destro. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, limita la coppia per giunto e toglie la coppia per insegnare i movimenti a mano.", ""),
]
report['steps'] = [dict(title=a, parts=b, text=c, hw=d) for a, b, c, d in STEPS]
# ---------------------------------------------------------------- exports
for p in PARTS:
    if p['export']:
        cq.exporters.export(cq.Workplane().add(p['shape']), os.path.join(OUT, p['export'] + ".stl"), tolerance=0.03, angularTolerance=0.15)
cq.exporters.export(cq.Workplane().add(LINK), os.path.join(OUT, "track_link.stl"), tolerance=0.02, angularTolerance=0.1)
def build_assy():
    order = list(JOINTS.keys())
    piv = {"base": (0, 0, 0)}; nodes = {"base": cq.Assembly(name="bricio")}
    for j in order: piv[j] = JOINTS[j][1]
    for j in order:
        par = JOINTS[j][0]; p = piv[j]; pp = piv[par]
        nodes[j] = cq.Assembly(name=j, loc=Loc(V(p[0] - pp[0], p[1] - pp[1], p[2] - pp[2])))
    for p in PARTS:
        pv = piv[p['group']]
        col = cq.Color(*p['color'], p['alpha']) if p['alpha'] < 1 else cq.Color(*p['color'])
        nodes[p['group']].add(p['shape'].moved(Loc(V(-pv[0], -pv[1], -pv[2]))), name=p['name'], color=col)
    depth = lambda j: 0 if j == "base" else 1 + depth(JOINTS[j][0])
    for j in sorted(order, key=depth, reverse=True): nodes[JOINTS[j][0]].add(nodes[j])
    return nodes["base"]
build_assy().export(os.path.join(OUT, "bricio.glb"), tolerance=0.08, angularTolerance=0.25)
report['joints'] = {k: dict(parent=v[0], pivot=v[1], axis=v[2]) for k, v in JOINTS.items()}
report['poses'] = {k: {j: round(a, 2) for j, a in v.items()} for k, v in POSES.items()}
report['cables'] = CABLES
json.dump(report, open(rp, "w", encoding="utf-8"), indent=1)
print(json.dumps({k: v for k, v in report.items() if k not in ('parts', 'joints', 'poses', 'bom_buy', 'interferences')}, indent=1)[:6000])
print("interferences:", len(report.get('interferences', [])))
for i in report.get('interferences', []): print(" ", i)
print(f"done in {time.time() - t0:.0f}s")
