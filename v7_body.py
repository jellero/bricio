# ---------------------------------------------------------------- registry
PARTS = []
DENS = dict(PLA=1.24, PETG=1.27, TPU=1.21, acrylic=1.19, Al=2.70)
FILL = dict(PLA=0.85, PETG=1.0, TPU=1.0, acrylic=1.0, Al=1.0)   # every mechanical part (PETG, TPU tracks) printed solid; PLA = shells only
def add(name, wp, color, group="base", kind="buy", mat=None, mass=None, export=None, check=True, alpha=1.0, cable=False):
    vals = [v for v in wp.vals() if isinstance(v, cq.Shape)] if isinstance(wp, cq.Workplane) else [wp]
    sh = vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)
    PARTS.append(dict(name=name, shape=sh, color=color, group=group, kind=kind, mat=mat, mass=mass,
                      export=export, check=check and not cable, alpha=alpha, cable=cable))
    return sh
C_BODY = (0.80, 0.89, 0.96); C_CORAL = (1.0, 0.47, 0.40); C_FRAME = (0.45, 0.47, 0.52); C_TRACK = (0.22, 0.23, 0.26)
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
TB_SCREW = (19.5, 24.0)                         # torso skeleton -> core screws |X|, |Y|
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
    c = c.cut(box(4.5, 14.2, YB + 2, YB + 10, z0 - 1, z0 + w + 1))          # cliff sensor window (between the idler axle head and the front wall)
    for px in (-16.5, 3.5):                                                 # 2 posts for the optical flow sensor (board 7 mm above the floor)
        c = c.union(cylZ(2.6, z0 + w - 0.1, FLOW_Z, px, FLOW_Y)).cut(cylZ(0.8, FLOW_Z - 5, FLOW_Z + 1, px, FLOW_Y))
    c = c.cut(rbox(-13.5, 0.5, FLOW_Y - 7.0, FLOW_Y + 7.0, z0 - 1, z0 + w + 1, 2.0))   # floor window under the lens
    c = c.cut(box(-12, -4, -y - 1, -y + w + 1, 18, 25))                    # power switch window
    c = c.cut(cylY(2.5, -y - 1, -y + w + 1, 8, 21))                        # USB-C charge port
    c = c.union(box(-(x - w), -(x - w) + 2, -36, 36, 51.5, 53.5)).union(box(x - w - 2, x - w, -36, 36, 51.5, 53.5))
    for sx in (-1, 1):                                                      # 4 bosses with M3 inserts: the torso skeleton bolts here
        for sy in (-1, 1): c = c.union(cylZ(3.5, z1 - 8.0, z1, sx * TB_SCREW[0], sy * TB_SCREW[1])).cut(cylZ(2.0, z1 - 6.0, z1 + 1, sx * TB_SCREW[0], sy * TB_SCREW[1]))
    return c
add("core", core(), C_FRAME, kind="print", mat="PETG", export="core")
add("core_tray", box(-(CORE['x'] - CORE['w']) + 0.2, CORE['x'] - CORE['w'] - 0.2, -36, 36, 53.5, 55.0), C_FRAME, kind="print", mat="PETG", export="core_tray")
for tag, y0, y1 in (("front", BE['d'] / 2 + 0.1, CORE['y']), ("rear", -CORE['y'], -BE['d'] / 2 - 0.1)):
    lid = fil(box(-CORE['x'], CORE['x'], -CORE['y'], CORE['y'], CORE['z1'], CORE['z1'] + 3.0), 11, "|Z").intersect(box(-99, 99, y0, y1, 0, 200))
    add(f"core_lid_{tag}", fil(lid, 1.2, ">Z"), C_BODY, kind="print", mat="PETG", export="core_lid")
# cells 2S2P, lying along Y in a 2x2 stack, pushed back to balance the arms
CELL_Y = -22.5                                  # as far back as the rear motor allows (was -6)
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
board("vl53l0x_cliff", 3.0, 15.7, YB + 1, YB + 11, CORE['z0'] + CORE['w'], CORE['z0'] + CORE['w'] + 3.0, 0.5, C_BLK)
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
TB_Z = (CORE['z1'] + 0.05, CORE['z1'] + 5.05)   # torso base plate: 5 mm printed PETG, triangular through-holes, right on the core
EL_Z = BE['z0'] + 6.4                            # electronics on printed bosses above the plate
SP_X, SP_T = 7.0, 4.6                            # printed side walls of the shoulder/neck frame: inner face |X|, thickness (outer face = shoulder servo rear face)
GR_X = SP_X + 1.2                                # depth of the deck guide grooves in the walls
def tri_prism(pts, plane, a0, a1):               # triangle (u, v) extruded along the plane normal from a0 to a1
    if plane == "XY": return cq.Workplane("XY", origin=(0, 0, a0)).polyline(pts).close().extrude(a1 - a0)
    if plane == "XZ": return cq.Workplane("XZ", origin=(0, a1, 0)).polyline(pts).close().extrude(a1 - a0)   # XZ normal is -Y
    return cq.Workplane("YZ", origin=(a0, 0, 0)).polyline(pts).close().extrude(a1 - a0)
def iso_pockets(u0, u1, v0, v1, a, rib, keep, plane, d0, d1):
    """triangular isogrid pockets inside the (u, v) rectangle, skipping any closer than r to a keep-out point (u, v, r)"""
    h = a * 3 ** 0.5 / 2; rin = a / (2 * 3 ** 0.5); k = (rin - rib / 2) / rin; out = None
    for j in range(int((v1 - v0) / h) + 1):
        vb = v0 + j * h
        for i in range(-1, int(2 * (u1 - u0) / a) + 2):
            ub = u0 + i * a / 2
            up = (i + j) % 2 == 0
            tri = [(ub, vb), (ub + a, vb), (ub + a / 2, vb + h)] if up else [(ub, vb + h), (ub + a, vb + h), (ub + a / 2, vb)]
            cu = sum(p[0] for p in tri) / 3; cv = sum(p[1] for p in tri) / 3
            tri = [(cu + (p[0] - cu) * k, cv + (p[1] - cv) * k) for p in tri]
            if not all(u0 <= p[0] <= u1 and v0 <= p[1] <= v1 for p in tri): continue
            rc = 2 * rin * k
            if any(((cu - ku) ** 2 + (cv - kv) ** 2) ** 0.5 < kr + rc for ku, kv, kr in keep): continue
            t = tri_prism(tri, plane, d0, d1); out = t if out is None else out.union(t)
    return out
H_FL = BE['z1'] - P['wall'] - 0.1                # top of the neck bearing housing flange (just under the shell top)
zb = Z_PAN_OUT - mg['top']; fl0 = zb + mg['fl_z']; DECK_Z = (fl0 + mg['fl_t'], fl0 + mg['fl_t'] + 2.5)
Z_BRG = BE['z1'] - 11.0                       # lower face of the two stacked 6800ZZ
GROM = (SH['y'] - 6.0, SH['z'] - 16.0)                                    # arm harness grommet (Y, Z), under the shoulder servo
def belly():
    w, d, z0, z1, t = BE['w'], BE['d'], BE['z0'], BE['z1'], P['wall']
    zc = (z0 + z1) / 2
    outer = profile_solid(w, z1 - z0, d, BE['r_top'], BE['r_bot'], BE['er']).translate((0, 0, zc))
    inner = profile_solid(w - 2 * t, z1 - z0 - 2 * t, d - 2 * t, BE['r_top'] - t, max(BE['r_bot'] - t, 0.5), BE['er'] - t).translate((0, 0, zc))
    b = outer.cut(inner)
    b = b.cut(box(-w, w, -d, d, z0 - 1, z0 + t + 0.5))                      # open bottom: the shell only covers the skeleton
    for ix in range(-3, 4):                                                 # speaker grille
        for iz in range(-3, 4):
            if ix * ix + iz * iz <= 10: b = b.cut(cylY(1.0, d / 2 - 4, d / 2 + 1, ix * 3.2, Z_SPK + iz * 3.2))
    b = b.cut(box(-4.5, 4.5, d / 2 - 4, d / 2 + 1, Z_TOF - 2.5, Z_TOF + 2.5))
    b = b.cut(cylZ(10.9, z1 - 4, z1 + 1, 0, 0))                             # the neck bearing housing (skeleton) passes the top
    for sy in (-1, 1): b = b.cut(cylZ(1.1, z1 - 4, z1 + 1, 0, sy * 12.6))   # 2 M2 from the collar into the housing flange: the only fixing of the shell
    for s in (1, -1):
        b = b.cut(cylX(10.6, s * (w / 2 - 4), s * (w / 2 + 1), SH['y'], SH['z']))          # shoulder horn passes the wall
        b = b.cut(cylX(3.2, s * (w / 2 - 4), s * (w / 2 + 1), *GROM))
    return b
add("belly", belly(), C_BODY, kind="print", mat="PLA", export="belly")
add("belly_badge", cylY(14.5, BE['d'] / 2 - 0.05, BE['d'] / 2 + 1.2, 0, Z_SPK).cut(cylY(11.0, 0, 99, 0, Z_SPK)), C_CORAL, kind="print", mat="PLA", export="belly_badge")
add("neck_collar", fil(cylZ(15.0, BE['z1'] + 0.05, BE['z1'] + 3.0, 0, 0), 1.0).cut(cylZ(5.6, 0, 300, 0, 0)).cut(cylZ(1.1, 0, 300, 0, 12.6)).cut(cylZ(1.1, 0, 300, 0, -12.6)), C_CORAL, kind="print", mat="PLA", export="neck_collar")
YBK = -BE['d'] / 2 + P['wall'] + 3.0
board("bus_interface_2ch", -20.0, 20.0, YBK, YBK + 5, 80.0, 100.0, 5.0)      # 2 half-duplex channels (74HC126 + 74HC04) on a 40 x 20 protoboard
board("esp32s3_zero", -11.75, 11.75, YBK + 5.5, YBK + 9.5, 73.5, 91.5, 2.5, C_BLK)
board("reg_6v_L_d36v50f6", 11.8, 37.2, -25.6, -0.2, EL_Z, EL_Z + 9.5, 7.0, (0.15, 0.45, 0.25))    # Pololu 6 V 5.5 A, on the skeleton plate: left arm + neck
board("reg_6v_R_d36v50f6", -37.2, -11.8, -25.6, -0.2, EL_Z, EL_Z + 9.5, 7.0, (0.15, 0.45, 0.25))  # right arm + head tilt
add("mpu6050", box(-38.3, -17.8, 10.5, 26.1, EL_Z, EL_Z + 1.6), (0.30, 0.18, 0.50), mass=1.0)
add("max98357a", box(18.0, 37.4, 10.5, 28.3, EL_Z, EL_Z + 3.0), (0.30, 0.18, 0.50), mass=1.2)
yfw = BE['d'] / 2 - P['wall']
add("vl53l0x_front", box(-6.35, 6.35, yfw - 3.2, yfw - 0.2, Z_TOF - 9.0, Z_TOF + 4.0), C_BLK, mass=0.6)
add("speaker_28mm", cylY(14.0, yfw - 6.0, yfw - 1.3, 0, Z_SPK), C_BLK, mass=3.5)
# torso skeleton, base: 2 mm aluminium plate bolted to the core (4 M3), carries the electronics and the frame; speaker cup + ToF holder printed on it
WALL_SCR = [(-18.0), (5.0)]                    # vertical M2.5 from under the base plate into each side wall
BOSS = [(14.3, -2.7), (34.7, -2.7), (34.7, -23.1), (14.3, -16.0), (-14.3, -2.7), (-34.7, -2.7), (-34.7, -23.1), (-14.3, -16.0),   # regulators
        (-35.8, 18.3), (-20.3, 18.3), (22.0, 19.4), (34.9, 19.4)]                                                                     # IMU, amplifier
GUS = (11.55, 20.0, 80.0, 16.0, 4.0)            # wall gusset: inner x, outer x, top z, insert |X| and Y (one M2.5 insert from below)
def torso_plate():
    """torso base plate + speaker cup + ToF holder in one print; walls bolted on from below through brass inserts"""
    zp0, zp1 = TB_Z
    f = rbox(-36.5, 36.5, -27.5, 27.5, zp0, zp1, 8.0)
    keep = [(sx * 9.3, py, 3.5) for sx in (-1, 1) for py in WALL_SCR] + [(sx * GUS[3], GUS[4], 3.5) for sx in (-1, 1)] + [(bx, by, 3.5) for bx, by in BOSS]
    pk = iso_pockets(-17.0, 17.0, -22.0, 21.0, 12.0, 3.0, keep, "XY", zp0 - 0.1, zp1 + 0.1)              # triangular through-holes (isogrid)
    if pk is not None: f = f.cut(pk)
    f = f.cut(rbox(-6.5, 6.5, -19.0, 19.0, zp0 - 1, zp1 + 1, 3.0)).cut(rbox(-15.0, 15.0, 17.5, 21.5, zp0 - 1, zp1 + 1, 2.0))   # cable openings into the core
    for sx in (-1, 1):
        for sy in (-1, 1): f = f.cut(cylZ(1.7, zp0 - 1, zp1 + 1, sx * TB_SCREW[0], sy * TB_SCREW[1])).cut(cylZ(3.0, zp1 - 3.0, zp1 + 1, sx * TB_SCREW[0], sy * TB_SCREW[1]))   # M3 into the core, head sunk
        for px, py in [(9.3, y_) for y_ in WALL_SCR] + [(GUS[3], GUS[4])]:
            f = f.cut(cylZ(1.4, zp0 - 1, zp1 + 1, sx * px, py)).cut(cylZ(2.5, zp0 - 1, zp0 + 2.0, sx * px, py))   # M2.5 up into the wall inserts, head sunk
    for bx, by in BOSS: f = f.union(cylZ(2.5, zp1 - 0.1, EL_Z, bx, by)).cut(cylZ(1.0, zp1 - 1, EL_Z + 1, bx, by))   # printed board bosses (M2.5 self-tapping)
    cup = cylY(15.4, yfw - 8.0, yfw - 0.9, 0, Z_SPK).cut(cylY(14.15, yfw - 6.1, yfw + 1, 0, Z_SPK)).cut(cylY(10.5, yfw - 9, yfw, 0, Z_SPK))   # speaker cup
    rot = lambda w, a: w.rotate((0, 0, Z_SPK), (0, 1, Z_SPK), a)
    for a in (0, 120, 240):                                                                            # snap fit: 3 lips over the speaker rim...
        cup = cup.union(rot(box(-2.6, 2.6, yfw - 1.3, yfw - 0.5, Z_SPK + 13.3, Z_SPK + 15.4), a))
    for a in (60, 180, 300):                                                                           # ...and 3 slots that let the cup flex
        cup = cup.cut(rot(box(-0.6, 0.6, yfw - 4.5, yfw + 1, Z_SPK + 13.9, Z_SPK + 15.8), a))
    cup = cup.cut(box(-6.7, 6.7, yfw - 3.4, yfw + 1, Z_TOF - 9.2, Z_TOF + 5))                          # notch: the ToF board sits on the cup rim
    for sx in (-1, 1): cup = cup.union(box(sx * 12.0, sx * 17.5, 21.5, yfw - 6.1, zp1 - 0.1, Z_SPK - 0.6))   # 2 posts, part of the plate
    tab = box(-11.0, 11.0, yfw - 7.0, yfw - 3.4, Z_SPK + 14.0, Z_TOF + 6.0)                              # front ToF holder above the cup
    for hx in (-10.0, 10.0): tab = tab.cut(cylY(0.8, yfw - 8, yfw, hx, Z_TOF))
    return f.union(cup).union(tab).clean()
add("torso_plate", torso_plate(), C_FRAME, kind="print", mat="PETG", export="torso_plate")
add("screws_inserts", box(-2.5, 2.5, -17, -9, 34 + DZ, 40 + DZ), (0.6, 0.6, 0.6), mass=22.0, check=False)
# shoulder STS3215 (axis X, body backwards, horn just outside the belly wall)
SHOULDER_HORNS = {}
for s, nm in ((1, "L"), (-1, "R")):
    b_, hf_, hb_ = st_parts((s * X_SC, SH['y'], SH['z']), (s, 0, 0), (0, -1, 0))
    add(f"servo_shoulder_sts3215_{nm}", b_, C_SERVO2, mass=55.0)
    SHOULDER_HORNS[nm] = (hf_, hb_)
# shoulder/neck frame, printed PETG: 2 side walls 4.6 mm thick (inner face ribbed below the deck), each screwed to its shoulder servo first;
# the neck bridge (pan deck + bearing housing in one print) drops into guide grooves in the walls from above and closes the frame; the walls stand on the base plate
DECK_T = DECK_Z[0] + 5.0
def shoulder_plate(s):
    xi, xo = SP_X, SP_X + SP_T
    z0 = TB_Z[1] + 0.05
    p = box(s * xi, s * xo, -20.8, 8.0, z0, 112.6)
    keep = [(py, z0 + 4, 1.5) for py in WALL_SCR] + [(SH['y'] - l, SH['z'] - st['hw'], 1.5) for l in st['holes_b']]
    xa, xb = (xi - 0.1, xo + 0.1) if s > 0 else (-(xo + 0.1), -(xi - 0.1))
    pk = iso_pockets(-20.0, 7.2, z0 + 0.8, 88.0, 8.5, 1.8, keep, "YZ", xa, xb)               # triangular through-holes
    if pk is not None: p = p.cut(pk)
    p = p.cut(box(s * xi - s * 0.1, s * GR_X, -16.2, 3.0, 89.0, 113))                                  # deck guide groove, open at the top
    p = p.cut(cylX(10.8, s * 5, s * 14, SH['y'], SH['z']))                                               # idler horn
    p = p.cut(cylZ(9.8, 102.0, 109.7, 0, 0))                                                             # pan horn + coupler
    p = p.cut(box(s * 5, s * 14, SH['y'] - st['conn'][1] - 0.6, SH['y'] - st['conn'][0] + 0.6, SH['z'] - st['conn'][2] - 0.6, SH['z'] + st['conn'][2] + 0.6))   # connectors
    p = p.cut(box(s * 5, s * 14, -21.0, -18.3, 78.0, 86.0))                                              # servo bus cable notch
    for l in st['holes_b']:
        for dz in (-st['hw'], st['hw']): p = p.cut(cylX(1.1, s * 5, s * 14, SH['y'] - l, SH['z'] + dz))  # 4 M2 into the servo rear face
    for py in WALL_SCR: p = p.cut(cylZ(1.8, z0 - 1, z0 + 5.5, s * 9.3, py))                              # brass insert M2.5 (screw from under the base plate)
    g = tri_prism([(s * GUS[0], z0), (s * GUS[1], z0), (s * GUS[0], GUS[2])], "XZ", 0.5, 7.5)              # outer gusset onto the base plate
    p = p.union(g).cut(cylZ(1.8, z0 - 1, z0 + 5.5, s * GUS[3], GUS[4]))
    for py in (-19.5, -8.0): p = p.cut(cylZ(0.9, 105.0, 113, s * 10.0, py))                              # from the neck bridge
    return p
for s, nm in ((1, "L"), (-1, "R")):
    add(f"shoulder_plate_{nm}", shoulder_plate(s), C_FRAME, kind="print", mat="PETG", export="shoulder_plate" if s > 0 else None)
def neck_bridge():
    """one print: pan servo deck (rails in the wall grooves) + rear column + bridge on the wall tops + housing of the two 6800ZZ"""
    top = 115.6; r_h = 12.5
    f = box(-(SP_X - 0.1), SP_X - 0.1, -22.35, 3.0, DECK_Z[0], DECK_T).union(box(-6.9, 6.9, 2.0, 10.5, DECK_Z[0], DECK_T))
    for s in (1, -1):
        f = f.union(box(s * (SP_X - 0.2), s * (GR_X - 0.1), -16.1, 2.9, 89.1, DECK_T))                 # rails in the wall grooves
        f = f.union(box(s * (SP_X - 0.2), s * (GR_X - 0.1), -16.1, -6.5, DECK_T - 0.1, 112.7))         # rails continue up to the bridge
    f = f.union(box(-(SP_X - 0.1), SP_X - 0.1, -22.35, -18.6, DECK_T - 0.1, 109.7))                      # rear column
    f = f.union(box(-(SP_X - 0.1), SP_X - 0.1, -20.8, 8.0, 109.6, 112.7)).union(box(-(SP_X + SP_T), SP_X + SP_T, -20.8, 13.0, 112.6, top))   # infill + bridge on the wall tops
    f = f.union(cylZ(r_h, top - 0.1, H_FL, 0, 0)).union(cylZ(14.0, H_FL - 4.0, H_FL, 0, 0)).union(cylZ(10.6, H_FL, BE['z1'] - 0.05, 0, 0))
    f = f.union(tri_prism([(-20.8, top - 0.1), (-r_h + 0.5, top - 0.1), (-r_h + 0.5, H_FL - 4.0)], "YZ", -1.2, 1.2))   # rear gusset
    f = f.cut(box(-mg['W'] / 2 - 0.3, mg['W'] / 2 + 0.3, -(mg['L'] - mg['out_off']) - 0.3, mg['out_off'] + 0.3, 0, 300)).cut(box(-2.0, 2.0, 0, mg['out_off'] + 1.0, 98.5, 101))   # servo body + output hump
    f = f.cut(cylZ(9.8, 101.5, 109.0, 0, 0))                                                             # pan horn
    bxc = mg['L'] / 2 - mg['out_off']
    for py in (-bxc - mg['hole_pitch'] / 2, -bxc + mg['hole_pitch'] / 2): f = f.cut(cylZ(0.9, 0, 109.0, 0, py))   # servo flange screws from below
    f = f.cut(cylZ(8.0, 100, Z_BRG, 0, 0)).cut(cylZ(P['b6800'][1] / 2 + 0.05, Z_BRG - 0.1, 300, 0, 0))
    for sy in (-1, 1): f = f.cut(cylZ(0.8, H_FL - 4.5, H_FL + 1, 0, sy * 12.6))
    for sx in (-1, 1):
        for py in (-19.5, -8.0): f = f.cut(cylZ(1.1, 105, top + 1, sx * 10.0, py)).cut(cylZ(2.1, top - 1.2, top + 1, sx * 10.0, py))   # M2 down into the walls
    return f
add("neck_bridge", neck_bridge(), C_FRAME, kind="print", mat="PETG", export="neck_bridge")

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
HF_FOOT_Y = 18.0                                                          # head frame feet / shell screws
VIS = dict(w=72.0, h=52.0, r=14.0, z=ZV - 0.5, t=1.2)                     # visor: printed in clear PETG tinted grey, 100% infill, taped on the flat face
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
    for x_ in (-12.0, 12.0):                                              # 2 M2 screws from below into the head frame feet: the shell only covers
        h = h.cut(cylZ(1.2, HE['z0'] - 1, HE['z0'] + 4, x_, HF_FOOT_Y))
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
yd1 = YF - P['head_wall'] - 0.2; yd0 = yd1 - P['disp'][2]
add("display_ili9341_2in4", box(-P['disp'][0] / 2, P['disp'][0] / 2, yd0, yd1, ZV - P['disp'][1] / 2, ZV + P['disp'][1] / 2), C_BLK, group="tilt", mass=20.0)
# head frame (PETG): the load-bearing skeleton of the head. It carries the tilt servo, the 683 bearing, the display, the XIAO and the camera;
# the shell slides over it and is held by 2 screws, so it carries nothing and can be reprinted or swapped without touching the electronics.
def head_frame():
    zr0, zr1 = Z_TILT - 6.0, Z_TILT + 6.0; yp0, yp1 = yd0 - 4.0, yd0 - 1.5; zp0, zp1 = ZV - 22.0, ZV + 36.0
    fr = box(flx - 3.5, flx - 0.05, by0 - ext, by1 + ext, zr0 - 2.0, zr1 + 2.0)                       # right cheek: tilt servo flange screws here
    fr = fr.union(box(flx - 3.5, flx - 0.05, by1 + ext - 4.0, yp1, zr0, zr1))                          # right rail to the front plate
    fr = fr.union(box(-11.5, -8.5, -6.0, yp1, zr0, zr1))                                               # left cheek + rail, 683 seat
    fr = fr.cut(cylX(P['b683'][1] / 2 + 0.05, -13, -7, 0, Z_TILT))
    fr = fr.union(box(-P['disp'][0] / 2 + 2.0, P['disp'][0] / 2 - 2.0, yp0, yp1, zp0, zp1))            # front plate behind the display
    for sx in (-1, 1):
        for sz in (-1, 1):                                                                             # 4 display standoffs (M2 into the display holes)
            fr = fr.union(cylY(2.5, yp1 - 0.1, yd0, sx * (P['disp'][0] / 2 - 2.5), ZV + sz * (P['disp'][1] / 2 - 2.5)))
            fr = fr.cut(cylY(0.8, yp0 - 1, yd0 + 1, sx * (P['disp'][0] / 2 - 2.5), ZV + sz * (P['disp'][1] / 2 - 2.5)))
    fr = fr.union(box(-12.0, 12.0, 3.0, yp0 + 0.1, ZV + 18.4, ZV + 19.95))                              # XIAO shelf
    cam = box(-6.0, 6.0, yp1 - 0.1, YF - 2.1, Z_CAM - 6.0, Z_CAM + 6.0)                                 # camera pocket above the display
    fr = fr.union(cam.cut(box(-4.45, 4.45, YF - 7.7, YF, Z_CAM - 4.4, Z_CAM + 4.4)).cut(box(-3.0, 3.0, yp0 - 1, YF, Z_CAM - 2.5, Z_CAM + 2.5)))
    fr = fr.cut(box(-20.0, -8.0, yp0 - 1, yp1 + 1, ZV + 8.0, ZV + 21.0))                               # display cable window
    for x_ in (-12.0, 12.0):                                                                           # feet down to the shell floor
        fr = fr.union(box(x_ - 3.5, x_ + 3.5, HF_FOOT_Y - 3.5, HF_FOOT_Y + 3.5, HE['z0'] + P['head_wall'] + 0.1, zr0 + 0.5))
        fr = fr.cut(cylZ(0.8, HE['z0'], HE['z0'] + 9.0, x_, HF_FOOT_Y))
    fr = fr.union(box(-12.0 - 3.5, -8.5, HF_FOOT_Y - 3.5, HF_FOOT_Y + 3.5, zr0, zr1)).union(box(flx - 3.5, 12.0 + 3.5, HF_FOOT_Y - 3.5, HF_FOOT_Y + 3.5, zr0, zr1))
    fr = fr.cut(box(x0t - 0.3, x0t + mg['H'] + 0.3, by0 - 0.3, by1 + 0.3, Z_TILT - mg['W'] / 2 - 0.3, Z_TILT + mg['W'] / 2 + 0.3))   # tilt servo body
    fr = fr.cut(cylX(6.3, 7.0, x0t + 0.1, 0, Z_TILT))
    return fr.clean()
add("head_frame", head_frame(), C_FRAME, group="tilt", kind="print", mat="PETG", export="head_frame")
add("xiao_esp32s3_sense", box(-10.5, 10.5, 5.0, 22.8, ZV + 20.0, ZV + 35.0), C_BLK, group="tilt", mass=7.0)   # 21 x 17.8 x 15 with the camera board
add("camera_ov3660", box(-4.25, 4.25, YF - 7.5, YF - 3.0, Z_CAM - 4.2, Z_CAM + 4.2).union(cylY(3.4, YF - 3.0, YF - 0.6, 0, Z_CAM)), C_BLK, group="tilt", mass=0.6)
add("antenna_ufl", box(-8, 8, -20, -19, ZV + 10, ZV + 16), (0.6, 0.5, 0.2), group="tilt", mass=0.5, check=False)
vis = cq.Workplane("XZ").sketch().rect(VIS['w'], VIS['h']).vertices().fillet(VIS['r']).finalize().extrude(-VIS['t']).translate((0, YF, VIS['z']))
add("visor_acrylic", vis, C_VISOR, group="tilt", kind="print", mat="PETG", export="visor", alpha=0.55)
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

# ---------------------------------------------------------------- ARMS: shoulder pitch, abduction, elbow, wrist pitch (STS3215, dual horn forks), wrist roll + gripper (SCS0009)
E_Z = SH['z'] - L1; W_Z = E_Z - L2
XR = X_AB                                     # wrist-roll axis |X|: centred under the wrist
ARM_WX, ARM_WY, LEG_T, ARM_WALL = 18.6, 21.7, 3.0, 2.4   # arm box half-width (X), half-depth incl. legs (Y), fork leg, walls
FA_WY = 15.2                                  # forearm half-depth
FA_R = FA_WY + 0.3                            # forearm half-depth in the arm plane (2D keep-out)
UA_BOT = E_Z + 25.0                           # upper arm box bottom: the forearm (radius < 24.5) turns under it
UA_TOP = SH['z'] - 17.0                       # upper arm box top: the abduction servo short end (radius 16.1) turns above it
FA_TOP = E_Z - 16.6                           # forearm top: the elbow servo short end turns above it
FA_BOT = W_Z + 16.0                           # forearm bottom: clear of the wrist servo connectors (13-15 above the axis)
WB_TOP = W_Z - math.hypot(P['st']['W'] / 2, P['st']['ax']) - 1.4   # wrist bridge top: the wrist servo corners turn above it
WB_BOT = WB_TOP - 3.0                         # wrist bridge underside: the roll horn is screwed here
RH_T = 1.25                                   # roll horn thickness
Z_RO = WB_BOT - RH_T - 0.55                   # roll servo output face: the SCS0009 hangs upside down, its body turns with the hand
es = P['es']
ES_TOP = es['H'] + es['hump_h']               # SCS0009 base -> output face
ES_EXT = (es['fl_span'] - es['L']) / 2        # flange overhang at each end
ES_HOLE = es['hp'] / 2                        # flange holes +- from the body centre (official drawing: 28.4 mm)
Z_RB = Z_RO - ES_TOP                          # roll servo base (lowest face)
Z_RF = Z_RB + es['fl_h']                      # roll servo flange underside: two posts of the blade hold it
RU0, RU1 = -es['out_off'], es['L'] - es['out_off']   # roll body along u = s*(x - X_AB), output end towards -u
R_HOLES = ((RU0 + RU1) / 2 - ES_HOLE, (RU0 + RU1) / 2 + ES_HOLE)
# 3-finger adaptive gripper on a blade: STS3032 lying beside the roll servo (output along +u); a 12-tooth pinion on its output drives a
# 24-tooth gear on shaft A (2 fingers on one central support); shaft A meshes 1:1 with shaft B (1 finger between two supports).
# Each finger: proximal + distal phalanx (distal curls with the proximal, ratio G_CPL); TPU pads on the inner faces.
gs = P['gs']
GY0 = SH['y'] + es['W'] / 2 + 1.5; GY1 = GY0 + gs['W']   # grip servo beside the roll servo (+Y)
GS_Y = (GY0 + GY1) / 2                        # grip servo output axis Y
G_EXT = (gs['fl_span'] - gs['L']) / 2
GZ1 = WB_BOT - 1.5 - G_EXT; GZ0 = GZ1 - gs['L']   # grip servo along Z: its upper flange tab clears the wrist bridge
GS_Z = GZ0 + gs['out_off']                    # grip servo output axis Z (output near the lower end)
GU_OUT = 3.7                                 # grip servo output face along u (output towards -u): the pinion sits at the hand centre
GU_B = GU_OUT + gs['H'] + gs['hump_h']        # grip servo base face
CH_U = (GU_B - gs['fl_h'] - gs['fl_t'] - 3.0, GU_B - gs['fl_h'] - gs['fl_t'])   # cheek: the grip servo flange screws here
GG_U = (GU_OUT - 7.2, GU_OUT - 0.2)           # gear plane, 7 mm face: the hand centre, between the fingers
G_RS, G_RF = 6.0, 12.0                        # gear pitch radii: pinion, finger shafts (module 1: 12 teeth and 24-tooth sectors)
GA_Y = GS_Y                                   # shaft A (2 fingers), right under the pinion
GB_Y = GA_Y - 2 * G_RF                        # shaft B (1 finger)
GC_Y = (GA_Y + GB_Y) / 2                      # grip centre Y (0.4 mm from the roll axis)
GP_Z = GS_Z - G_RS - G_RF                     # finger shafts Z
BL_T = 3.0
BL_TOP = GZ0 - G_EXT - 0.45; BL_BOT = BL_TOP - BL_T   # blade
F_LP, F_LD, F_T, F_W = 26.0, 22.0, 10.0, 8.5   # phalanx lengths, thickness (Y, at the base), width (u)
F_WB = 12.0                                    # B finger width: its hub carries the 7 mm B sector in a slot
LUG_A = 6.3                                   # the two A fingers sit outside +-LUG_A; two thin supports hold shaft A beside the sector
F_U = {"a": (LUG_A + 0.3 + F_W / 2, -(LUG_A + 0.3 + F_W / 2)), "b": (0.0,)}   # finger centres along u
LUG_B = ((F_WB / 2 + 0.3, F_WB / 2 + 4.3), (-(F_WB / 2 + 4.3), -(F_WB / 2 + 0.3)))  # two supports around the B finger
BU = (-(LUG_A + 0.3 + F_W + 1.5), max(RU1 + ES_EXT, CH_U[1]) + 0.5)   # blade along u
BY = (GB_Y - 6.5, max(GY1, GA_Y + 6.0) + 8.0) # blade along Y
G_OPEN0 = float(os.environ.get('G_OPEN0', 85.0)); G_CPL = 0.6; G_MAX = G_OPEN0 + 10.0   # open spread (deg), distal coupling, closing range (deg)
PAD_T = 1.5
def finger_face(g, t):                        # inner pad face Y (relative to the grip centre) of side A at distance t along the distal
    p = math.radians(G_OPEN0 - g); q = math.radians(G_OPEN0 - g - G_CPL * g)
    y = (GA_Y - GC_Y) + F_LP * math.sin(p) + t * math.sin(q) - (F_T / 2 + PAD_T) * math.cos(q)
    z = GP_Z - F_LP * math.cos(p) - t * math.cos(q)
    return y, z
def grip_angle_for(width):
    lo, hi = 0.0, G_MAX
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if 2 * finger_face(mid, F_LD / 2)[0] > width else (lo, mid)
    return (lo + hi) / 2
G_OPEN_MM = 2 * finger_face(0, F_LD - 3)[0]
G_OPEN_MAX = G_MAX
G_HALF = G_OPEN0 / 2                          # rest: fingers half open
G_RCONT = (F_LP + F_LD / 2) / 10              # contact radius from the finger shaft, cm (grip force)
R_PAD, R_TIP = 0.0, F_LD / 2 + 4.0            # (fk) tip below the grip centre
LG = W_Z - finger_face(grip_angle_for(18.6), F_LD / 2)[1]   # wrist -> grip centre (test cube held)
H_BOT = GP_Z - F_LP - F_LD - 4.0
HX_O = max(-BU[0], BU[1])
SLIDE = {}
def es_servo_x(s, xb, d, yc, zc_out, along, es=es):
    """SCS0009 (or another servo in the same layout), output axis along X at (yc, zc_out): base face at |X| = xb, output face at xb + d * top."""
    ES_TOP = es['H'] + es['hump_h']; ES_EXT = (es['fl_span'] - es['L']) / 2; ES_HOLE = es['hp'] / 2
    X = lambda t: s * (xb + d * t)
    za = zc_out - along * es['out_off']; zb_ = zc_out + along * (es['L'] - es['out_off'])
    sv = box(X(0), X(es['H']), yc - es['W'] / 2, yc + es['W'] / 2, za, zb_)
    sv = sv.union(box(X(es['H'] - 0.01), X(ES_TOP), yc - es['W'] / 2, yc + es['W'] / 2, za, za + along * es['hump_l']))
    sv = sv.union(box(X(es['fl_h']), X(es['fl_h'] + es['fl_t']), yc - es['W'] / 2, yc + es['W'] / 2, za - along * ES_EXT, zb_ + along * ES_EXT))
    sv = sv.union(cylX(2.0, X(ES_TOP - 0.01), X(ES_TOP + es['spl']), yc, zc_out))
    zm = (za + zb_) / 2
    for hz in (zm - ES_HOLE, zm + ES_HOLE): sv = sv.cut(cylX(0.9, X(es['fl_h'] - 1), X(es['fl_h'] + 3), yc, hz))
    return sv
def gear_pts(cy, cz, rp, phase, a_lo=None, a_hi=None, m=1.0, back=0.05):
    """involute spur outline in (Y, Z), module m, 20 deg: the whole gear, or a pie with the teeth whose centres fall in [a_lo, a_hi] (deg)."""
    zt = round(2 * rp / m); pitch = 360.0 / zt; ap = math.radians(20.0)
    ra, rf, rb = rp + m, rp - 1.25 * m, rp * math.cos(ap)
    inv = lambda a: math.tan(a) - a
    half = math.pi / (2 * zt) - back / rp
    r0 = max(rb, rf)
    rs = [r0 + (ra - r0) * k / 5 for k in range(6)]
    off = lambda r: half + inv(ap) - inv(math.acos(min(1.0, rb / r)))
    P = lambda r, a: (cy + r * math.cos(a), cz + r * math.sin(a))
    cs = [phase + pitch * k for k in range(-zt, 2 * zt)]
    cs = [c for c in cs if phase - 1e-6 <= c < phase + 360 - 1e-6] if a_lo is None else [c for c in cs if a_lo <= c <= a_hi]
    pts = [] if a_lo is None else [(cy, cz)]
    for c in sorted(cs):
        cr = math.radians(c)
        pts.append(P(rf, cr - off(r0)))
        pts += [P(r, cr - off(r)) for r in rs]
        pts += [P(r, cr + off(r)) for r in reversed(rs)]
        pts.append(P(rf, cr + off(r0)))
    return pts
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
    G = {k: f"{k}{nm}" for k in ("sh", "ab", "el", "wr", "ro", "ga", "gb", "da", "db", "gs")}
    xc = s * X_AB
    hf_, hb_ = SHOULDER_HORNS[nm]
    add(f"horn_shoulder_{nm}", hf_, C_METAL, group=G['sh'], mass=3.0, check=False)
    add(f"horn_shoulder_idler_{nm}", hb_, C_METAL, group=G['sh'], mass=2.0, check=False)
    # shoulder bracket (sh): printed PETG U: thick plate on the shoulder horn (8.4 mm), two cheeks on the abduction servo faces,
    # 2 mm next to the servo, thickened outwards to 4.5 mm wherever the upper arm never sweeps (ab 0..85 deg); triangular through-holes
    xp0, xp1 = BE['w'] / 2 + 0.6, X_AB - ST_W - 1.1
    yc0, yc1, yc2 = ST_T + 0.05, ST_T + 2.05, ST_T + 4.55
    xe = X_AB + ST_W + 1.0
    br = box(s * xp0, s * xp1, SH['y'] - yc1, SH['y'] + yc1, SH['z'] - 13.0, SH['z'] + 37.0)
    for sy in (-1, 1):
        ch = box(s * xp0, s * xe, SH['y'] + sy * yc0, SH['y'] + sy * yc1, SH['z'] + 4.0, SH['z'] + 37.0)
        thick = box(s * xp0, s * xe, SH['y'] + sy * (yc1 - 0.1), SH['y'] + sy * yc2, SH['z'] + 4.0, SH['z'] + 37.0)
        thick = thick.cut(cylY(13.4, SH['y'] - 40, SH['y'] + 40, xc, SH['z'])).cut(box(xc - s * 1.0, xc + s * 30.0, SH['y'] - 40, SH['y'] + 40, SH['z'] - 20, SH['z'] + 13.8))
        br = br.union(ch).union(thick)
    br = br.cut(cylY(10.6, SH['y'] - yc1 - 1, SH['y'] + yc1 + 1, xc, SH['z']))                       # abduction horns turn here
    br = br.cut(box(xc - 9.8, xc + 9.8, SH['y'] - yc2 - 1, SH['y'] - yc0 + 0.5, SH['z'] + st['conn'][0] - 0.8, SH['z'] + st['conn'][1] + 0.8))   # rear connectors
    for hh in horn_holes((0, SH['y'], SH['z']), 'x', s * (xp0 - 1), s * (xp1 + 1)): br = br.cut(hh)
    for sy, ls in ((1, st['holes_f']), (-1, st['holes_b'])):
        for l in ls:
            for dx in (-st['hw'], st['hw']): br = br.cut(cylY(1.1, SH['y'] + sy * (yc0 - 1), SH['y'] + sy * (yc2 + 1), xc + dx, SH['z'] + l))
    # triangular through-holes: plate (along X) above the horn, cheeks (along Y) above the servo
    kp = [(SH['y'] + 7.0 * math.cos(math.radians(45 + 90 * a)), SH['z'] + 7.0 * math.sin(math.radians(45 + 90 * a)), 2.0) for a in range(4)]
    xa, xb = sorted((s * (xp0 - 0.1), s * (xp1 + 0.1)))
    pk = iso_pockets(SH['y'] - 15.6, SH['y'] + 15.6, SH['z'] + 11.5, SH['z'] + 35.5, 10.0, 2.4, kp, "YZ", xa, xb)
    if pk is not None: br = br.cut(pk)
    for sy, ls in ((1, st['holes_f']), (-1, st['holes_b'])):
        kc = [(xc + dx, SH['z'] + l, 2.2) for l in ls for dx in (-st['hw'], st['hw'])] + [(xc, SH['z'], 13.0)]
        u0, u1 = sorted((s * (xp1 + 0.8), s * (xe - 1.0)))
        ya, yb = sorted((SH['y'] + sy * (yc0 - 0.1), SH['y'] + sy * (yc2 + 0.1)))
        pk = iso_pockets(u0, u1, SH['z'] + (14.5 if sy > 0 else 17.5), SH['z'] + 35.5, 9.0, 2.2, kc, "XZ", ya, yb)
        if pk is not None: br = br.cut(pk)
    br = fil(br, 1.0, "|X")
    add(f"shoulder_bracket_{nm}", br, C_BODY, group=G['sh'], kind="print", mat="PETG", export="shoulder_bracket" if s > 0 else None)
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
    ua = fil(ua, 0.8, "|Y")
    # triangular through-holes: the two legs (normal to Y) and the two walls beside the elbow servo (normal to X)
    for sy in (-1, 1):
        ya, yb = sorted((SH['y'] + sy * (HORN_F - 0.1), SH['y'] + sy * (ARM_WY + 0.1)))
        pk = iso_pockets(xc - ARM_WX + 1.6, xc + ARM_WX - 1.6, UA_BOT + 1.6, UA_TOP - 1.0, 8.0, 2.0, [(xc, SH['z'], 14.0)], "XZ", ya, yb)
        if pk is not None: ua = ua.cut(pk)
    for sx, l in ((s, st['holes_f'][1]), (-s, st['holes_b'][1])):
        xa, xb = sorted((xc + sx * (ST_T + 0.2), xc + sx * (ARM_WX + 0.1)))
        kc = [(SH['y'] + dy, E_Z + l, 2.6) for dy in (-st['hw'], st['hw'])] + [(SH['y'], UA_TOP, 5.5)]
        pk = iso_pockets(SH['y'] - HORN_F + 1.1, SH['y'] + HORN_F - 1.1, UA_BOT + 1.6, UA_TOP - 1.6, 8.0, 2.0, kc, "YZ", xa, xb)
        if pk is not None: ua = ua.cut(pk)
    add(f"upper_arm_{nm}", ua, C_BODY, group=G['ab'], kind="print", mat="PETG", export="upper_arm" if s > 0 else None)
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
    # triangular through-holes: the walls beside the wrist servo (normal to X) and the front/back walls (normal to Y)
    for sx, l in ((s, st['holes_f'][1]), (-s, st['holes_b'][1])):
        xa, xb = sorted((xc + sx * (ST_T + 0.2), xc + sx * (ARM_WX + 0.1)))
        kc = [(SH['y'] + dy, W_Z + l, 2.6) for dy in (-st['hw'], st['hw'])]
        pk = iso_pockets(SH['y'] - FA_WY + 1.6, SH['y'] + FA_WY - 1.6, FA_BOT + 1.6, FA_TOP - 1.6, 8.0, 2.0, kc, "YZ", xa, xb)
        if pk is not None: fa = fa.cut(pk)
    for sy in (-1, 1):
        ya, yb = sorted((SH['y'] + sy * (FA_WY - ARM_WALL - 0.1), SH['y'] + sy * (FA_WY + 0.1)))
        pk = iso_pockets(xc - ARM_WX + 1.6, xc + ARM_WX - 1.6, FA_BOT + 1.6, FA_TOP - 1.6, 8.0, 2.0, [], "XZ", ya, yb)
        if pk is not None: fa = fa.cut(pk)
    add(f"forearm_{nm}", fa, C_BODY, group=G['el'], kind="print", mat="PETG", export="forearm" if s > 0 else None)
    b_, hf_, hb_ = st_parts((xc, SH['y'], W_Z), (s, 0, 0), (0, 0, 1))         # wrist pitch: axis X, body up inside the forearm
    add(f"servo_wrist_sts3215_{nm}", b_, C_SERVO2, group=G['el'], mass=55.0)
    add(f"horn_wrist_{nm}", hf_, C_METAL, group=G['wr'], mass=3.0, check=False)
    add(f"horn_wrist_idler_{nm}", hb_, C_METAL, group=G['wr'], mass=2.0, check=False)
    # wrist (wr): one printed fork on the wrist horns, a bridge under the wrist servo sweep, as deep as the hub (24 mm)
    U = lambda u: s * (X_AB + u)
    def wleg(u0, u1):
        a, b = sorted((U(u0), U(u1)))
        prof = cq.Workplane("YZ").moveTo(SH['y'] - 12.0, WB_BOT).lineTo(SH['y'] - 12.0, W_Z).threePointArc((SH['y'], W_Z + 12.0), (SH['y'] + 12.0, W_Z)).lineTo(SH['y'] + 12.0, WB_BOT).close()
        l = prof.extrude(b - a).translate((a, 0, 0))
        for hh in horn_holes((xc, SH['y'], W_Z), 'x', a - 1, b + 1): l = l.cut(hh)
        return l
    wb = wleg(HORN_F + 0.05, HORN_F + LEG_T).union(wleg(-HORN_F - LEG_T, -HORN_F - 0.05))
    wb = wb.union(box(U(-HORN_F - LEG_T), U(HORN_F + LEG_T), SH['y'] - 12.0, SH['y'] + 12.0, WB_BOT, WB_TOP))
    wb = fil(wb, 1.0, "|X")
    wb = wb.cut(cylZ(2.6, WB_BOT - 1, WB_TOP + 1, xc, SH['y']))                      # roll servo spline + horn screw
    for du in (-5.0, 5.0): wb = wb.cut(cylZ(0.9, WB_BOT - 1, WB_TOP + 1, U(du), SH['y']))   # roll horn screws
    add(f"wrist_block_{nm}", wb, C_BODY, group=G['wr'], kind="print", mat="PETG", export="wrist_block" if s > 0 else None)
    add(f"roll_horn_{nm}", cylZ(6.0, WB_BOT - RH_T, WB_BOT - 0.02, xc, SH['y']), C_WHITE, group=G['wr'], mass=0.3, check=False)
    # roll servo (ro), upside down: output in the horn, body turns with the hand, flange tabs on two posts of the blade
    rs = box(U(RU0), U(RU1), SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, Z_RB, Z_RB + es['H'])
    rs = rs.union(box(U(RU0), U(RU0 + es['hump_l']), SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, Z_RB + es['H'] - 0.01, Z_RO))
    rs = rs.union(cylZ(2.0, Z_RO - 0.01, Z_RO + es['spl'] - 0.6, xc, SH['y']))
    rs = rs.union(box(U(RU0 - ES_EXT), U(RU1 + ES_EXT), SH['y'] - es['W'] / 2, SH['y'] + es['W'] / 2, Z_RF, Z_RF + es['fl_t']))
    for hu in R_HOLES: rs = rs.cut(cylZ(0.9, Z_RF - 1, Z_RF + 3, U(hu), SH['y']))
    add(f"servo_roll_{nm}", rs, C_SERVO2, group=G['ro'], mass=13.0)
    # grip servo (ro): STS3032 lying beside it, output towards -u over the hidden gears, flange screwed to the cheek
    X = U; zs, ys = GS_Z, GS_Y
    sv = box(U(GU_OUT + gs['hump_h']), U(GU_B), GY0, GY1, GZ0, GZ1)
    sv = sv.union(box(U(GU_OUT), U(GU_OUT + gs['hump_h'] + 0.01), GY0, GY1, GZ0, GZ0 + gs['hump_l']))
    sv = sv.union(cylX(2.4, U(GU_OUT - 2.0), U(GU_OUT + 0.01), ys, zs))
    gzc = (GZ0 + GZ1) / 2; ghz = (gzc - gs['hp'] / 2, gzc + gs['hp'] / 2); uf = GU_B - gs['fl_h']
    fl = box(U(uf - gs['fl_t']), U(uf), GY0, GY1, GZ0 - G_EXT, GZ1 + G_EXT)
    for hz in ghz: fl = fl.cut(cylX(0.9, U(CH_U[0] - 1), U(uf + 1), ys, hz))
    add(f"servo_grip_sts3032_{nm}", sv.union(fl), C_SERVO2, group=G['ro'], mass=20.0)
    # blade (ro): one printed piece: the plate, 2 posts for the roll servo, the cheek, the end plate over the gears,
    # 1 central support for the A pair, 2 supports for the B finger
    bl = fil(box(U(BU[0]), U(BU[1]), BY[0], BY[1], BL_BOT, BL_TOP), 6.0, "|Z")
    RUC = (RU0 + RU1) / 2
    for hu in R_HOLES:
        u0, u1 = (RU0 - ES_EXT, RU0 - 0.2) if hu < RUC else (RU1 + 0.2, RU1 + ES_EXT)
        bl = bl.union(box(U(u0), U(u1), SH['y'] - 4.0, SH['y'] + 4.0, BL_TOP - 0.1, Z_RF - 0.02))
        bl = bl.cut(cylZ(0.8, Z_RF - 8, Z_RF + 1, U(hu), SH['y']))
    ck = box(U(CH_U[0]), U(CH_U[1]), GY0 - 0.2, GY1 + 2.6, BL_TOP - 0.1, GZ1 + G_EXT - 0.3)
    ck = ck.cut(box(U(CH_U[0] - 1), U(CH_U[1] + 1), GY0 - 0.25, GY1 + 0.25, GZ0 - 0.25, GZ1 + 0.25))   # the servo body passes
    for hz in ghz: ck = ck.cut(cylX(0.8, U(CH_U[0] - 1), U(CH_U[1] + 1), ys, hz))
    bl = bl.union(fil(ck, 1.0, "|X"))
    def lug(u0, u1, yy): return box(U(u0), U(u1), yy - 5.0, yy + 5.0, GP_Z, BL_BOT + 0.1).union(cylX(5.0, U(u0), U(u1), yy, GP_Z))
    for u0, u1 in ((GG_U[1] + 0.3, LUG_A), (-LUG_A, GG_U[0] - 0.3)): bl = bl.union(lug(u0, u1, GA_Y))   # the A sector turns between them
    for u0, u1 in LUG_B: bl = bl.union(lug(u0, u1, GB_Y))
    bl = bl.cut(box(U(GG_U[0] - 0.3), U(GG_U[1] + 0.3), GB_Y - 2.0, GA_Y + 12.5, BL_BOT - 1, BL_TOP + 1))   # slot: the sectors turn through the blade
    for yy in (GA_Y, GB_Y): bl = bl.cut(cylX(1.6, U(BU[0] - 1), U(BU[1] + 1), yy, GP_Z))
    keep = [(U(hu), SH['y'], 6.0) for hu in R_HOLES] + [(xc, GA_Y, 11.0), (xc, GB_Y, 11.0), (U((CH_U[0] + CH_U[1]) / 2), GS_Y, 9.0), (xc, SH['y'], 2.0)]
    xa, xb = sorted((U(BU[0] + 2.5), U(BU[1] - 2.5)))
    pk = iso_pockets(xa, xb, BY[0] + 2.5, BY[1] - 2.5, 10.0, 2.4, keep, "XY", BL_BOT - 0.1, BL_TOP + 0.1)   # triangular through-holes
    if pk is not None: bl = bl.cut(pk)
    for side, gy in (("a", GA_Y), ("b", GB_Y)):                                    # pockets under the blade: the finger hubs turn here
        fw_ = F_W if side == "a" else F_WB
        for uc in F_U[side]: bl = bl.cut(box(U(uc - fw_ / 2 - 0.5), U(uc + fw_ / 2 + 0.5), gy - 6.5, gy + 6.5, GP_Z, GP_Z + F_T / 2 + 1.1))
    add(f"hand_{nm}", bl, C_BODY, group=G['ro'], kind="print", mat="PETG", export="hand" if s > 0 else None)
    # gears (module 1, 20 deg involute): 12-tooth pinion on the servo (turns 2x the fingers); shaft A carries one piece with two
    # half-moon sectors, full and toothed along the whole stroke (up: pinion, in: shaft B); the B sector sits in a slot of the B finger hub.
    def sector(gy, arcs, phase):
        g_ = cylX(4.0, U(GG_U[0]), U(GG_U[1]), gy, GP_Z)
        for a0, a1 in arcs:
            g_ = g_.union(plate_x(gear_pts(gy, GP_Z, G_RF, phase, a0, a1), U(GG_U[0]), U(GG_U[1])))
        return g_.cut(cylX(1.55, U(GG_U[0] - 1), U(GG_U[1] + 1), gy, GP_Z))
    pin = plate_x(gear_pts(ys, zs, G_RS, 270.0), U(GG_U[0]), U(GG_U[1]))
    add(f"grip_gear_s_{nm}", pin.cut(cylX(2.45, U(GU_OUT - 2.1), U(GG_U[1] + 1), ys, zs)).cut(cylX(1.1, U(GG_U[0] - 1), U(GG_U[1] + 1), ys, zs)),
        C_WHITE, group=G['gs'], kind="print", mat="PETG", export="grip_gear_s" if s > 0 else None)
    add(f"grip_gear_a_{nm}", sector(GA_Y, ((75.0, 190.0 + G_MAX),), 97.5), C_WHITE, group=G['ga'], kind="print", mat="PETG", export="grip_gear_a" if s > 0 else None)
    SECT_B = sector(GB_Y, ((-(G_MAX + 10.0), 15.0),), 0.0)                                  # B sector: sits in a slot of the B finger hub
    add(f"grip_gear_b_{nm}", SECT_B, C_WHITE, group=G['gb'], kind="print", mat="PETG", export="grip_gear_b" if s > 0 else None)
    for gk, gy, u_end in (("a", GA_Y, F_U['a'][0] + F_W / 2 + 0.3), ("b", GB_Y, LUG_B[0][1] + 0.3)):
        add(f"shaft_grip_{gk}_{nm}", cylX(1.5, U(-u_end), U(u_end), gy, GP_Z), C_METAL, group=G['g' + gk], mass=1.0, check=False)
    # fingers: built pointing down in the shaft frame, then spread by G_OPEN0 (A towards +Y, B towards -Y)
    def rot(w, ang, py, pz): return w.rotate((0, 0, 0), (1, 0, 0), ang).translate((0, py, pz))
    for side, gy, sgn in (("a", GA_Y, 1), ("b", GB_Y, -1)):
        kz = -F_LP
        for k_, uc in enumerate(F_U[side]):
            fwd = F_W if side == "a" else F_WB
            u0_, u1_ = uc - fwd / 2, uc + fwd / 2
            yi_ = -sgn * F_T / 2                                                      # inner face (straight); outer face tapers
            def taper(z0, z1, t0, t1, ua, ub):
                return plate_x([(yi_, z0), (yi_ + sgn * t0, z0), (yi_ + sgn * t1, z1), (yi_, z1)], X(ua), X(ub))
            pr = cylX(F_T / 2 + 0.5, X(u0_), X(u1_), 0, 0).union(taper(0, kz + 5.2, F_T, F_T - 1.0, u0_, u1_))
            for c0, c1 in ((u0_, u0_ + 2.0), (u1_ - 2.0, u1_)):
                pr = pr.union(taper(kz + 5.3, kz, F_T - 1.0, F_T - 1.0, c0, c1)).union(cylX((F_T - 1.0) / 2, X(c0), X(c1), yi_ + sgn * (F_T - 1.0) / 2, kz))
            pr = pr.cut(cylX(1.55, X(u0_ - 1), X(u1_ + 1), 0, 0)).cut(cylX(0.8, X(u0_ - 1), X(u1_ + 1), yi_ + sgn * (F_T - 1.0) / 2, kz))
            di = cylX((F_T - 1.0) / 2 - 0.2, X(u0_ + 2.3), X(u1_ - 2.3), yi_ + sgn * (F_T - 1.0) / 2, kz).union(taper(kz, kz - 5.6, F_T - 1.0, F_T - 1.4, u0_ + 2.3, u1_ - 2.3))
            di = di.union(taper(kz - 5.6, kz - F_LD + 3.2, F_T - 1.4, 6.4, u0_, u1_)).union(cylX(3.2, X(u0_), X(u1_), yi_ + sgn * 3.2, kz - F_LD + 3.2))
            di = di.cut(cylX(0.8, X(u0_ - 1), X(u1_ + 1), yi_ + sgn * (F_T - 1.0) / 2, kz))
            yi = yi_
            pp = box(X(u0_ + 0.5), X(u1_ - 0.5), yi, yi - sgn * PAD_T, kz + 6.0, -7.0)
            dp = box(X(u0_ + 0.5), X(u1_ - 0.5), yi, yi - sgn * PAD_T, kz - F_LD + 3.2, kz - 6.0)
            ang = sgn * G_OPEN0
            tag = f"{side}{k_}"
            fw = rot(pr, ang, gy, GP_Z)
            if side == "b": fw = fw.cut(cylX(6.0, X(GG_U[0] - 0.2), X(GG_U[1] + 0.2), gy, GP_Z)).cut(SECT_B)   # hub slot for the B sector
            add(f"finger_{tag}_{nm}", fw, C_TRACK, group=G['g' + side], kind="print", mat="PETG", export="finger" if (s > 0 and tag == "a0") else ("finger_b" if (s > 0 and side == "b") else None))
            add(f"finger_tip_{tag}_{nm}", rot(di, ang, gy, GP_Z), C_TRACK, group=G['d' + side], kind="print", mat="PETG", export="finger_tip" if (s > 0 and tag == "a0") else None)
            add(f"finger_pad_{tag}p_{nm}", rot(pp, ang, gy, GP_Z), C_CORAL, group=G['g' + side], kind="print", mat="TPU", export="finger_pad" if (s > 0 and tag == "a0") else None)
            add(f"finger_pad_{tag}d_{nm}", rot(dp, ang, gy, GP_Z), C_CORAL, group=G['d' + side], kind="print", mat="TPU")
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
    cable(f"cable_arm_wrist_{nm}", [(s * (X_AB - 17.4), SH['y'] - 9.0, W_Z + 12), (s * (X_AB - 17.4), SH['y'] - 14.0, W_Z), (s * (X_AB - 10.0), SH['y'] - 14.0, WB_TOP), (s * (X_AB - 10.0), SH['y'] - 14.0, WB_BOT - 1.0)], 0.6, "blu", group=f"wr{nm}", conductors="bus ST + SC polso -> rotazione", awg=28)
    cable(f"cable_hand_loop_{nm}", [(s * (X_AB - 10.0), SH['y'] - 14.0, WB_BOT - 1.0), (s * (X_AB - 10.0), SH['y'] - 14.0, Z_RB + 6.0), (s * (X_AB + RU1 - 2.0), SH['y'] - 7.0, Z_RB + 3.0)], 0.6, "blu", group=f"wr{nm}", conductors="anello bus (rotazione ±90°)", awg=28)
    cable(f"cable_hand_{nm}", [(s * (X_AB + RU1 - 2.0), SH['y'] - 6.6, Z_RB + 2.0), (s * (X_AB + RU1 - 2.0), SH['y'] - 6.6, BL_TOP + 1.5), (s * (X_AB + GU_B + 1.5), GS_Y, BL_TOP + 1.5), (s * (X_AB + GU_B + 1.5), GS_Y, GZ0 + 4.0)], 0.6, "blu", group=f"ro{nm}", conductors="bus ST -> servo pinza", awg=28)
cable("cable_neck_base", [(-12, YBK + 5.5, 98), (-6, -14, 101), (-1, 6.5, 73.5 + DZ)], 1.6, "wht", conductors="5V 6V GND GND TX RX DATA-ST", awg=28)
cable("cable_neck_tube", [(0, 0, Z_PAN_OUT + 7.5), (0, 0, TUBE_TOP - 0.5)], 1.7, "wht", group="pan", conductors="7 fili Ø0.9 mm nel tubo Ø8", awg=28)
cable("cable_head", [(0, -3, Z_TILT + 6), (0, -12, ZV - 4), (0, -6, ZV + 22), (0, 4, ZV + 23.8)], 1.4, "wht", group="tilt", conductors="alimentazione + UART + tilt", awg=28)
cable("cable_display", [(-6, 8, ZV + 23.8), (-14, 20, ZV + 22), (-14, yd0 - 1.5, ZV + 15)], 1.0, "blk", group="tilt", conductors="SPI display (8)", awg=30)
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
for nm in ("L", "R"):
    for base in ("upper_arm", "forearm"):
        split_part(f"{base}_{nm}", SH['y'], ("hb", "hf"))                          # clamshell halves, servo axes lie in the split plane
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
    JOINTS[J['ga']] = (J['ro'], (0, GA_Y, GP_Z), (-1, 0, 0))                    # + = side A closes
    JOINTS[J['gb']] = (J['ro'], (0, GB_Y, GP_Z), (-1, 0, 0))                    # pose value -g: side B closes
    JOINTS[J['gs']] = (J['ro'], (0, GS_Y, GS_Z), (1, 0, 0))                     # pinion: pose value 2g (G_RF / G_RS)
    o_ = math.radians(G_OPEN0)
    def knuckle(gy, sgn):                                                         # distal pivot: (yi + 3.5, -F_LP) in the finger frame, spread by sgn*G_OPEN0
        yk, zk, a = -sgn * (F_T / 2 - (F_T - 1.0) / 2), -F_LP, math.radians(sgn * G_OPEN0)
        return (0, gy + yk * math.cos(a) - zk * math.sin(a), GP_Z + yk * math.sin(a) + zk * math.cos(a))
    JOINTS[J['da']] = (J['ga'], knuckle(GA_Y, 1), (-1, 0, 0))
    JOINTS[J['db']] = (J['gb'], knuckle(GB_Y, -1), (-1, 0, 0))
def jloc(j, ang):
    par, p, ax = JOINTS[j]
    if j in SLIDE: return Loc(V(ax[0] * ang * SLIDE[j], ax[1] * ang * SLIDE[j], ax[2] * ang * SLIDE[j]))
    return Loc(V(*p)) * Loc(V(0, 0, 0), V(*ax), ang) * Loc(V(-p[0], -p[1], -p[2]))
def world_loc(group, pose):
    if group == "base": return Loc()
    return world_loc(JOINTS[group][0], pose) * jloc(group, pose.get(group, 0))
def posed(pose): return [(p, p['shape'].moved(world_loc(p['group'], pose))) for p in PARTS]

# ---------------------------------------------------------------- arm kinematics + pose search (2D, conservative keep-outs)
LIM = dict(sh=(-10, 170), ab=(-5, 95), el=(-95, 95), wr=(-95, 95), ro=(-90, 90), g=(0, G_OPEN_MAX))
def fk(a1, a2, a3):
    r = math.radians
    E = (SH['y'] + L1 * math.sin(r(a1)), SH['z'] - L1 * math.cos(r(a1)))
    W = (E[0] + L2 * math.sin(r(a1 + a2)), E[1] - L2 * math.cos(r(a1 + a2)))
    G = (W[0] + LG * math.sin(r(a1 + a2 + a3)), W[1] - LG * math.cos(r(a1 + a2 + a3)))
    return E, W, G
RE = RS + LINK_T / 2 + GROUSER_H + 0.5
HAND_R = max(SH['y'] - BY[0], BY[1] - SH['y']) + 0.6   # blade half-depth in the arm plane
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
def clear2d(a1, a2, a3, margin=2.0, head=True):
    S = (SH['y'], SH['z']); E, W, G = fk(a1, a2, a3)
    for (a, b, r) in ((S, E, R_AB), (E, W, FA_R), (W, G, HAND_R)):
        for (y, z) in seg_pts(a, b):
            rr = r + margin
            if r != HAND_R and z - rr < 1.0: return False                                       # ground (links)
            if head and HE['yc'] - HE['d'] / 2 - rr < y < YF + 1.0 + rr and z + rr > HE['z0']: return False   # head (and ears); 2D = whole width
            if track_dist(y, z) < rr: return False                                            # track modules
    tip = (G[0] + (R_TIP - R_PAD) * math.sin(math.radians(a1 + a2 + a3)), G[1] - (R_TIP - R_PAD) * math.cos(math.radians(a1 + a2 + a3)))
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
GRIP_CUBE = grip_angle_for(CUBE + 0.6)
pick = search(CUBE / 2 + 3.5, [0, 5, 10, 15, 20, 25, 30, 35, 40, 45], 50, 200)
show = search(ZV + 2, [180, 170, 160, 150], 55, 160)
BALL_D = 40.0                                  # ping-pong ball: the hand comes down vertical, the ball goes up between the fingers
def _fpt(g, yf, zf, distal):                   # side A finger point (finger frame) -> (y from the grip centre, z) at grip angle g
    if distal:
        ky, kz, c = -F_T / 2 + (F_T - 1.0) / 2, -F_LP, math.radians(-G_CPL * g)
        yf, zf = ky + (yf - ky) * math.cos(c) - (zf - kz) * math.sin(c), kz + (yf - ky) * math.sin(c) + (zf - kz) * math.cos(c)
    p = math.radians(G_OPEN0 - g)
    return (GA_Y - GC_Y) + yf * math.cos(p) - zf * math.sin(p), GP_Z + yf * math.sin(p) + zf * math.cos(p)
def _segs(g):                                   # pad faces of side A (proximal, distal) as 2D segments, many points
    yp = -F_T / 2 - PAD_T
    return [[_fpt(g, yp, -7.0 - (F_LP - 13.0) * k / 12, False) for k in range(13)],
            [_fpt(g, yp, -F_LP - 6.0 - (F_LD - 9.2) * k / 12, True) for k in range(13)]]
def _dseg(pts, y, z):
    best = (1e9, None)
    for (y0, z0), (y1, z1) in zip(pts, pts[1:]):
        dy, dz = y1 - y0, z1 - z0; t = max(0.0, min(1.0, ((y - y0) * dy + (z - z0) * dz) / (dy * dy + dz * dz)))
        py, pz = y0 + t * dy, z0 + t * dz; d = math.hypot(y - py, z - pz)
        if d < best[0]: best = (d, (py, pz))
    return best
def _dA(g, y, z):
    return min((_dseg(sg, y, z) for sg in _segs(g)), key=lambda x: x[0])
BALL_RA = math.sqrt((BALL_D / 2) ** 2 - (F_U['a'][0] - F_W / 2 + 0.5) ** 2)   # ball section in the plane of the A pads' inner edge
BALL_RB = BALL_D / 2
def _balance(g, z):                              # ball centre y where both sides are equally far from touching
    lo, hi = -8.0, 8.0
    for _ in range(40):
        m_ = (lo + hi) / 2
        h = (_dA(g, m_, z)[0] - BALL_RA) - (_dA(g, -m_, z)[0] - BALL_RB)
        lo, hi = (m_, hi) if h > 0 else (lo, m_)
    y = (lo + hi) / 2
    return y, _dA(g, y, z)[0] - BALL_RA
def _tip_z(g):
    cy, cz = _fpt(g, -F_T / 2 + 3.2, -F_LP - F_LD + 3.2, True)
    return cz - 3.2
def _contact(zc):                               # close from open until the first touch: (g, y centre, contact A, contact B) or None
    if _balance(0.0, zc)[1] < 1.0: return None                                   # the open hand must come down over it with 1 mm play
    for k in range(int(G_MAX * 10) + 1):
        gg = k / 10.0; y, e = _balance(gg, zc)
        if e <= 0:
            lo, hi = max(0.0, gg - 0.1), gg
            for _ in range(20):
                m_ = (lo + hi) / 2; lo, hi = (lo, m_) if _balance(m_, zc)[1] <= 0 else (m_, hi)
            y, _ = _balance(hi, zc)
            return hi, y, _dA(hi, y, zc)[1], _dA(hi, -y, zc)[1]
    return None
def _ball_grip():                                # ball height in the hand: first touch on the fingertip pads, as far under the equator as it goes
    best = None
    zc = GP_Z - F_T / 2 - 1.5 - BALL_D / 2
    while zc > GP_Z - F_LP - F_LD:
        r = _contact(zc)
        if r:
            g, y, ca, cb = r
            wrap = min(math.degrees(math.atan2(zc - ca[1], abs(ca[0] - y))), math.degrees(math.atan2(zc - cb[1], abs(-cb[0] - y))))
            floor_ok = _tip_z(g) >= zc - BALL_D / 2 + 1.5                              # fingertips 1.5 mm above the floor
            top_ok = zc + BALL_D / 2 <= GP_Z - max(F_T / 2 + 0.5, (G_RF + 1.0) * math.sin(math.radians(max(0.0, 46.0 - g)))) - 1.0
            if floor_ok and top_ok and (best is None or wrap > best[0]): best = (wrap, g, y, zc, ca, cb)
        zc -= 0.25
    if best is None: raise RuntimeError("ball: no grip found")
    return best[1:]
GRIP_BALL, BALL_YC, BALL_ZC, _ca, _cb = _ball_grip()
BALL_WRAP = (math.degrees(math.atan2(BALL_ZC - _ca[1], abs(_ca[0] - BALL_YC))), math.degrees(math.atan2(BALL_ZC - _cb[1], abs(-_cb[0] - BALL_YC))))   # contact below the equator (deg)
print("ball grip", round(GRIP_BALL, 2), "centre", round(BALL_YC, 2), round(BALL_ZC - GP_Z, 2), "wrap A/B", [round(x, 1) for x in BALL_WRAP], "tip", round(_tip_z(GRIP_BALL) - (BALL_ZC - BALL_D / 2), 2), flush=True)
BALL_L, BALL_DY = W_Z - BALL_ZC, GC_Y + BALL_YC - SH['y']   # wrist -> ball centre in the hand frame
def solve_ball(gy, gz, ga, head=True):
    a = math.radians(ga)
    W = (gy - BALL_DY * math.cos(a) - BALL_L * math.sin(a), gz - BALL_DY * math.sin(a) + BALL_L * math.cos(a))
    for a1, a2 in ik2(*W):
        a3 = ga - a1 - a2
        if ok_lim(a1, a2, a3) and clear2d(a1, a2, a3, head=head): return (round(a1, 2), round(a2, 2), round(a3, 2))
    return None
def _tips_floor(ga, g):                          # lowest fingertip above the floor, ball on the floor, hand tilted by ga
    a = math.radians(ga); lo = 1e9
    for sg in (1, -1):
        ty, tz = _fpt(g, -F_T / 2 + 3.2, -F_LP - F_LD + 3.2, True); ty *= sg
        dy, dz = ty - BALL_YC, tz - BALL_ZC
        lo = min(lo, BALL_D / 2 + dy * math.sin(a) + dz * math.cos(a) - 3.2)
    return lo
def search_ball():                            # hand nearly vertical, wrist kept off its end stop (the wide wrist block)
    cands = []
    for ga in range(0, 46):
        if min(_tips_floor(ga, gg) for gg in (0.0, GRIP_BALL)) < 1.5: continue
        if len(cands) > 40: break
        for gy in [50 + 0.5 * k for k in range(360)]:
            r = solve_ball(gy, BALL_D / 2, ga)
            if r and r[2] > -88:
                a_ = math.radians(ga)                                                # the open hand comes in along its own axis: the open V only
                for lift in (25, 22, 20, 18, 16, 14, 12, 10, 8):                     # gains play as it rises; longest stroke the arm reaches
                    up = solve_ball(gy + lift * math.sin(a_), BALL_D / 2 + lift * math.cos(a_), ga, head=False)   # checked in 3D (pose sopra_palla)
                    if up: cands.append((lift, gy, ga, r, up)); break
    if not cands: return None
    lift, gy, ga, r, up = max(cands, key=lambda c: (c[0], -c[2]))
    return gy, ga, r, up, lift
pick_ball = search_ball()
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
        out.update({J['sh']: a1, J['ab']: ab, J['el']: a2, J['wr']: a3, J['ro']: ro if nm == "L" else -ro, J['ga']: g, J['gb']: -g, J['da']: G_CPL * g, J['db']: -G_CPL * g, J['gs']: (G_RF / G_RS) * g})
    return out
def first_clear(cands, margin=1.0):
    for c in cands:
        if ok_lim(*c) and clear2d(*c, margin): return c
    raise AssertionError("no clear pose in " + str(cands[:3]))
WAVE = first_clear([(a1, a2, 0) for a1 in (120, 125, 130, 115, 135, 110, 140) for a2 in (45, 50, 40, 55, 35, 60, 30, 65, 70)])
UP = first_clear([(a1, a2, 0) for a1 in (110, 115, 105, 120, 100) for a2 in (40, 35, 45, 30, 50, 25, 55, 60)])
POSES = {
    "riposo": dict(pan=0, tilt=0, **arm_pose(*REST, G_HALF)),
    "presa": dict(pan=0, tilt=-35, **arm_pose(*pick[2], GRIP_CUBE)),
    "presa_ruotata": dict(pan=0, tilt=-35, **arm_pose(*pick[2], GRIP_CUBE, 90)),
    "presa_palla": dict(pan=0, tilt=-35, **arm_pose(*pick_ball[2], GRIP_BALL)),
    "sopra_palla": dict(pan=0, tilt=-35, **arm_pose(*pick_ball[3], 0.0)),
    "mostra": dict(pan=0, tilt=-10, **arm_pose(*show[2], GRIP_CUBE, 45)),
    "saluta": dict(pan=25, tilt=12, **arm_pose(*REST, G_HALF, 0, ("L",)), **arm_pose(*WAVE, G_HALF, 45, ("R",))),
    "saluta2": dict(pan=25, tilt=12, **arm_pose(*REST, G_HALF, 0, ("L",)), **arm_pose(*WAVE, G_HALF, -45, ("R",))),
    "braccia_su": dict(pan=0, tilt=10, **arm_pose(*UP, G_HALF * 0.5)),
    "braccia_aperte": dict(pan=0, tilt=10, **arm_pose(0, 0, 0, G_HALF, 0, ("L", "R"), 85)),
    "abbraccio": dict(pan=0, tilt=-10, **arm_pose(80, 0, 0, G_HALF, 0, ("L", "R"), 35)),
    "testa_su": dict(pan=90, tilt=20, **arm_pose(*REST, G_HALF)),
    "testa_giu": dict(pan=-90, tilt=-20, **arm_pose(*REST, G_HALF)),
}
