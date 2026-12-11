"""Bricio v7 - "braccia forti": Feetech STS3215 (19 kg*cm class, dual horn) on shoulders, abduction, elbows and wrists,
shoulder gravity springs, aluminium shoulder brackets, 2.4" face behind a smoked acrylic visor.

STS3032 on neck and head, SCS0009 on wrist rolls and grippers. ST bus (STS3215 + STS3032) and SC bus (SCS0009) are separate;
power is split by side on two 6 V 5.5 A regulators.

v2: 4-axis arms (shoulder MG90S, elbow / wrist / gripper ES9051, geared two-finger gripper),
restyled head / belly / track fenders, all v1 interference problems fixed.
World frame: X = lateral (+ = robot's left), Y = forward, Z = up. mm, g.
Run:  python bricio7_cad.py        (GLB_ONLY=1 skips the checks and reuses report.json)
"""
import math, json, os, time
import cadquery as cq
from cadquery import Vector as V, Location as Loc

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out7"); os.makedirs(OUT, exist_ok=True)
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
         st=dict(L=45.4, W=24.8, T=15.9, ax=10.2, far=35.2, horn_r=10.0, horn_t=18.7, holes_f=(8.3, 29.0), holes_b=(8.3, 32.8), hw=10.25,
                 conn=(13.05, 15.1, 8.6, 19.4)),   # STS3215 from the official SO-ARM100 STEP: body 45.4 x 24.8 x 31.8, axis 10.2 from the end, horns both sides
         gs=dict(L=23.2, W=12.1, H=22.5, hump_l=11.8, hump_h=4.0, spl=2.0, out_off=5.5, fl_h=15.9, fl_t=2.5, fl_span=32.5, hp=27.8),   # gripper STS3032 in the SCS0009 layout (gear boss as a box)
         es=dict(L=23.25, W=12.1, H=21.0, hump_l=15.15, hump_h=4.2, spl=3.1, out_off=5.95, fl_h=16.7, fl_t=1.7, fl_span=32.5, hp=28.4),  # SCS0009, from the official SC09 STEP (Waveshare)
         disp=(70.5, 43.3, 6.0), xiao=(21.0, 17.8, 9.0), jewel=(23.3, 3.3),
         b6800=(10.0, 19.0, 5.0), b683=(3.0, 7.0, 3.0), b624=(4.0, 13.0, 5.0), mr105=(5.0, 10.0, 4.0), wall=2.0, head_wall=1.8)
PITCH, NTEETH = 6.0, 14
RS = NTEETH * PITCH / (2 * PI)                # 13.37 sprocket pitch radius
TW = 36.0                                     # track width (wide)
CORE = dict(x=22.0, y=53.0, z0=12.0, z1=66.0, w=3.0)   # narrow central chassis between the tracks
GAP = 2.5
TX = CORE['x'] + GAP + TW / 2                # 42.5 track centre |X|
WZ = RS + 2.9                                 # bottom wheel axis height
ZT = 46.0                                     # top wheel axis height (tall track, climbing ramps)
YB = 60.0                                     # bottom wheels |Y| (ground contact): v7 arms lift ~300 g, the base must not tip before they do (was 44)
LINK_T = 2.4; GROUSER_H = 1.6; GTOOTH_H = 3.2; KNUCKLE_R = 1.7
RIM_R = RS - LINK_T / 2 - 0.6
DZ = 38.0                                     # everything above the drive base sits this much higher than v3
BE = dict(w=92.0, d=72.0, z0=28.0 + DZ, z1=86.0 + DZ, r_top=14.0, r_bot=10.0, er=10.0)
HE = dict(w=96.0, h=80.0, d=68.0, yc=2.0, z0=105.0 + DZ, r=30.0, er=9.0)   # 6 mm taller: 2.4" face + camera above the visor
Z_PAN_OUT = 67.0 + DZ                         # pan servo 3 mm lower: room for horn + flange under the bearings
Z_TILT = 117.0 + DZ
ZV = 142.0 + DZ                               # display centre height
# arms
SH = dict(y=14.1, z=62.0 + DZ)                # shoulder pitch axis (X)
DX = 3.3                                      # arm moved out to make room for the abduction joint
X_AB = 68.5                                   # abduction axis |X| = arm plane: the 43.4 mm wide arm clears the 92 mm belly
R_AB = 22.0                                   # upper-arm half-depth (fork legs on the abduction horns)
L1, L2, LG = 56.0, 56.0, 84.0                 # shoulder->elbow, elbow->wrist, wrist->grip centre (STS3215 is 45 mm long: each segment holds one)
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
lo, hi = YB - 10.0, YB + 30.0                 # search range follows the base length
for _ in range(60):
    m = (lo + hi) / 2
    if build_path(track_circles(m))['tot'] < NL * PITCH: lo = m
    else: hi = m
YT = (lo + hi) / 2
PATH = build_path(track_circles(YT))
Y_REAR, Y_FRONT = -YB, YB                     # ground contact span
CORE['y'] = round(YT + 12.5, 1)               # room for the staggered motors + clamps
