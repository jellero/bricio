
# ---------------------------------------------------------------- checks
def bb_overlap(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin)
ALLOWED = [("belly_back", "belly_main"), ("head_shell_back", "head_shell_main"), ("finger_a", "finger_b"), ("grip_gear", "grip_gear"), ("motor_clamp", "motor_"), ("bearing_mr105", "core"), ("ear_", "head_shell"), ("visor", "head_shell"), ("neck_collar", "belly"), ("belly_badge", "belly")]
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
    down = {"sh": set(J.values()), "ab": set(J.values()) - {J['sh']}, "el": set(J.values()) - {J['sh'], J['ab']}, "wr": {J['wr'], J['ro'], J['ga'], J['gb'], J['da'], J['db'], J['gs']}}
    def torque(joint, obj):
        t = sum(x['m'] * (piv_z[joint] - x['c'][2]) for x in apm if x['g'] in down[joint])
        return (t + obj * (piv_z[joint] - (W_Z - LG))) / 10000.0
    servo_t = dict(sh=16.5, ab=16.5, el=16.5, wr=16.5)   # stall: STS3215 16.5 kg*cm at 6 V (Feetech datasheet; 19.5 at 7.4 V)
    tq = {j: dict(empty=round(torque(j, 0), 3), g50=round(torque(j, 50), 3), servo=servo_t[j],
                  margin50=round(servo_t[j] / max(torque(j, 50), 0.01), 1),
                  max_obj_2x=round(((servo_t[j] / 2) - torque(j, 0)) * 10000 / (piv_z[j] - (W_Z - LG)), 0),
                  max_obj_cont=round((6.5 - torque(j, 0)) * 10000 / (piv_z[j] - (W_Z - LG)), 0)) for j in ("sh", "ab", "el", "wr")}
    grip_force = 4.5 * (G_RF / G_RS) / (2 * G_RCONT) * 9.81   # STS3032 stall (4.5 kg*cm), 1:2 gears, shared by both sides: squeeze at the pads
    ball_w, ball_hits = {}, []                    # the ball in its pose: centre from the hand frame, overlap with every part, fingertips vs floor
    pzb = POSES['presa_palla']
    for nm_, s_ in (("L", 1), ("R", -1)):
        c_ = cq.Vertex.makeVertex(s_ * X_AB, GC_Y + BALL_YC, BALL_ZC).moved(world_loc(ARM_JOINTS[nm_]['ro'], pzb)).Center()
        ball_w[nm_] = [round(c_.x, 2), round(c_.y, 2), round(c_.z, 2)]
    sph = {nm_: cq.Solid.makeSphere(BALL_D / 2, cq.Vector(*ball_w[nm_])) for nm_ in ball_w}
    for p_, sh_ in posed(pzb):
        for nm_, sp_ in sph.items():
            if not bb_overlap(sh_, sp_): continue
            try: v_ = sh_.intersect(sp_).Volume()
            except Exception: v_ = -1
            if v_ > 0.05 or v_ < 0: ball_hits.append(dict(part=p_['name'], side=nm_, vol=round(v_, 2)))
    tip_floor = min(sh_.BoundingBox().zmin for p_, sh_ in posed(pzb) if p_['name'].startswith('finger'))
    print("  ball centres", ball_w, "hits", ball_hits, "fingertips above floor", round(tip_floor, 2), flush=True)
    report['arm'] = dict(dof=6, L1=L1, L2=L2, LG=round(LG, 1), reach=round(L1 + L2 + LG, 1), arm_mass_g=round(sum(x['m'] for x in apm), 1), torques=tq,
                         roll_torque_kgcm="< 0.05 (oggetto centrato)", grip_force_N=round(grip_force, 2),
                         grip_open_mm=round(G_OPEN_MM, 1), grip_cube_deg=round(GRIP_CUBE, 1), grip_cpl=G_CPL, ball_d=BALL_D, grip_ball_deg=round(GRIP_BALL, 1), pick_ball=dict(y=pick_ball[0], grip_abs=pick_ball[1], joints=pick_ball[2], above=pick_ball[3]), ball_c=ball_w, ball_hits=ball_hits, ball_wrap_deg=[round(x, 1) for x in BALL_WRAP], ball_tip_floor=round(tip_floor, 2), ball_lift_mm=pick_ball[4],
                         pick=dict(y=pick[0], grip_abs=pick[1], joints=pick[2]), show=dict(y=show[0], grip_abs=show[1], joints=show[2]),
                         rest=REST, limits=LIM)
    rpm = 180.0; MOT_T = 0.6; Wt = M / 1000 * 9.81; Lc = Y_FRONT - Y_REAR; Bt = 2 * TX
    F_track = 0.6 * Wt * Lc / 1000 / 4 / (Bt / 1000) + 0.05 * Wt / 2
    report['drive'] = dict(rpm=rpm, speed_mm_s=round(rpm / 60 * 2 * PI * RS, 0), track_links=NL, wheelbase=round(Lc, 1), track_gauge=Bt,
                           pivot_turn_torque_per_motor_kgcm=round(F_track * RS / 1000 / 9.81 * 100, 3), n20_rated_torque_kgcm=MOT_T, motor="N20 1:150 HP 6 V con encoder (stallo ≈2.4 kg·cm)", track_width=TW, track_height=round(ZT + RS + LINK_T / 2 + GROUSER_H, 1),
                           track_length=round(2 * (YT + RS + LINK_T / 2 + GROUSER_H), 1), obstacle_mm=round(WZ + (ZT - WZ) * 0.6, 0), core_clearance=CORE['z0'], gap=GAP,
                           slope_max_deg=round(math.degrees(math.asin(min(1, 2 * MOT_T * 9.81 / 100 / (RS / 1000) / Wt * 0.8))), 0))
    loads = dict(xiao_wifi_cam=(260, 380), esp32_body=(60, 120), display=(25, 30), motors=(2 * 120, 2 * 450),
                 servos_14=(450, 9000), leds_audio=(60, 400), sensors=(35, 45))
    avg_W = sum(v[0] for v in loads.values()) * 5 / 1000 / 0.88
    report['power'] = dict(pack="2S2P 18650 3000 mAh (7.2 V, 6000 mAh)", pack_Wh=round(2 * 2 * 3.6 * 3.0, 1), avg_W=round(avg_W, 2),
                           peak_A_5V6V=round(sum(v[1] for v in loads.values()) / 1000, 1), hours=round(2 * 2 * 3.6 * 3.0 * 0.9 / avg_W, 1),
                           rails=dict(logic="MP1584 a 5 V", servo="2× Pololu D36V50F6 a 6 V, uno per lato (braccio + collo o testa), 5.5 A ciascuno; dati: bus ST (STS3215, STS3032) e bus SC (SCS0009)", motors="TB6612 da batteria diretta (7.4 V)"), loads=loads)
    report['cables'] = CABLES
    print("checks done", f"{time.time() - t0:.0f}s", flush=True)

# ---------------------------------------------------------------- BOM (bought parts)
# (component, qty, where, approx unit price EUR at low-cost online sellers 2026, real size, holes/interface, status, model part prefix)
BOM = [
 ("Cella 18650 3000 mAh", 4, "pacco 2S2P nel telaio", 2.5, "Ø18.4 × 65.2 mm, 47 g", "linguette a nichel saldate a punti", "standard", "cell_"),
 ("BMS/caricatore 2S IP2326 15 W USB-C", 1, "ripiano telaio", 2.0, "≈ 31 × 20 × 5 mm", "piazzole B+ BM B-, uscita", "dimensioni variano per venditore: misurare", "bms_"),
 ("Interruttore a slitta SS-12F15", 1, "retro telaio", 0.2, "≈ 10 × 6 × 5 mm", "2 fori M2 a 15 mm", "da misurare", "power_switch"),
 ("Modulo MP1584EN", 1, "logica a 5 V (telaio)", 0.6, "22 × 17 × 4 mm", "piazzole IN+ IN- OUT+ OUT-; 3 A max, 1.8 A continui", "verificato", "buck_"),
 ("Regolatore Pololu D36V50F6 (6 V 5.5 A)", 2, "fondo della pancia, uno per lato", 22.0, "25.4 × 25.4 × 9.5 mm, 7 g", "3 fori M2", "verificato (Pololu)", "reg_6v"),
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
 ("Squadretta folle posteriore per STS3215", 8, "lato opposto all'uscita di ogni STS3215", 1.5, "disco Ø20, 4 fori a 7 mm dal centro", "si avvita sul perno posteriore del servo", "inclusa in alcune confezioni: controlla prima di ordinarla", "horn_elbow_idler"),
 ("Tondino acciaio Ø3 mm, tagliato a 27 mm e 18 mm", 4, "alberi delle dita: 2 per pinza (A 27 mm, B 18 mm)", 0.3, "", "", "standard", "shaft_grip"),
 ("Vite M1.6 × 10 + dado autobloccante", 12, "perni delle falangi in punta: 6 per pinza", 0.05, "", "", "standard", "finger_tip"),
 ("Inserti a caldo in ottone M2.5 × 4", 6, "pareti delle spalle: 3 per parete, dove si avvitano alla piastra base", 0.1, "Ø esterno 3.5", "", "standard", "shoulder_plate"),
 ("Epossidica bicomponente 5 minuti", 1, "blocca i 6800ZZ nella loro sede stampata", 4.0, "", "", "standard", "neck_bridge"),
 ("Vite M3 × 14 + inserto a caldo M3", 1, "perno tilt (6 mm nel blocco a T)", 0.15, "", "gira nel 683ZZ", "standard", "tilt_pin"),
 ("Grano M3 × 4", 2, "tubo collo: flangia e blocco a T", 0.05, "", "", "standard", "neck_tblock"),
 ("Filamento 1.75 mm (spezzoni da 36 mm)", 2 * NL, "perni dei cingoli", 0.0, "", "", "standard", "link_"),
 ("Servo seriale Feetech STS3215 (versione 7.4 V)", 8, "2 spalle, 2 aperture, 2 gomiti, 2 polsi", 16.0, "45.2 × 24.7 × 35 mm, 55 g; 16.5 kg·cm stallo a 6 V (19.5 a 7.4 V), ≈6.5 continui", "doppia squadretta (uscita + folle), fori M2 sulle due facce; bus TTL, ritorno posizione (12 bit), carico, velocità, tensione, temperatura", "verificato (STEP ufficiale del braccio SO-ARM100)", "servo_elbow_sts3215"),
 ("Servo seriale Feetech STS3032", 4, "collo, testa, 2 pinze", 15.0, "23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V", "bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello", "misure da distributore: verificare alette e fori", "servo_pan"),
 ("Servo seriale Feetech SCS0009", 2, "2 rotazioni del polso", 9.0, "23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo", "fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione", "verificato (STEP ufficiale SC09)", "servo_roll"),
 ("Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori)", 1, "coperchio pancia", 2.0, "40 × 20 mm", "2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus ST (STS3215 + STS3032), bus SC (SCS0009)", "schema Feetech/Waveshare", "bus_interface"),
 ("ESP32-S3 Zero (Waveshare)", 1, "coperchio pancia", 4.5, "23.5 × 18 mm (24.8 con USB-C)", "bordi castellati da saldare", "verificato", "esp32s3"),
 ("XIAO ESP32S3 Sense", 1, "testa", 14.0, "21 × 17.8 × 15 mm con scheda camera", "camera su flat", "verificato", "xiao"),
 ("Display 2.4\" ILI9341 240×320 (Waveshare)", 1, "faccia, dietro la visiera", 12.0, "70.5 × 43.3 mm, area attiva 48.96 × 36.72", "SPI 4 fili; posizione dell'area attiva sul modulo da controllare", "misure Waveshare", "display"),
 ("IMU MPU6050 (GY-521)", 1, "piastra base dello scheletro", 1.2, "≈ 20.5 × 15.5 mm", "2 fori Ø3", "verificato", "mpu6050"),
 ("Sensore di flusso ottico PAA5100JE (Pimoroni, versione near)", 1, "sotto il telaio, davanti alle batterie", 20.0, "24 × 24.5 × 5 mm", "SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine", "verificato (Pimoroni); posizione della lente da controllare sul pezzo", "optical_flow"),
 ("ToF VL53L0X", 2, "frontale e anti-caduta", 1.3, "13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU)", "2 fori M2", "verificato", "vl53l0x"),
 ("Ampli I2S MAX98357A", 1, "pancia", 1.5, "19.4 × 17.8 × 3 mm", "", "verificato", "max98357a"),
 ("Altoparlante 28 mm 8 Ω 1 W", 1, "pancia", 0.8, "Ø28 × 5 mm", "", "standard", "speaker"),
 ("Inserti a caldo M2/M2.5/M3 + viti (M2 × 6 per gli STS3215, M2.5 × 6 per le squadrette)", 110, "", 0.05, "", "", "standard", "screws"),
 ("Cavo siliconico + connettori JST/Dupont", 1, "vedi tabella cablaggio", 4.0, "", "", "", "cable_"),
 ("Filamento: PLA azzurro pastello e corallo, PETG crema e grigio, TPU 95A", 1, "circa 750 g", 14.0, "", "", "", ""),
]
report['bom_buy'] = BOM
report['cost_eur'] = round(sum(r[1] * r[3] for r in BOM), 0)
PNOTE = {"core": "PETG, 4 pareti, 30% gyroid, fondo sul piatto", "core_tray": "PETG, piatto", "core_lid": "PETG o PLA azzurro pastello, faccia sopra in basso",
         "motor_clamp": "PETG 100%", "spacer": "PETG 100%", "sprocket": "PETG 50%, di fianco", "idler": "PETG 50%, di fianco", "track_link": "TPU 95A, 4 pareti, a lotti da 25",
         "hubcap": "PLA corallo", "belly_main": "PLA azzurro pastello, apertura dietro sul piatto, supporti", "belly_back": "PLA azzurro pastello, faccia esterna sul piatto",
         "belly_badge": "PLA corallo", "neck_collar": "PLA corallo", "torso_plate": "PETG, di piatto, supporti sotto la tazza dell'altoparlante, 5 perimetri, 40% gyroid", "shoulder_plate": "PETG, di fianco con la faccia liscia sul piatto, 5 perimetri, 40% gyroid", "neck_bridge": "PETG, ponte sul piatto e sede dei cuscinetti in alto, supporti sotto la piastrina del servo, 5 perimetri", "finger_ball": "TPU 85A, 2 perimetri, 15% gyroid: sfera morbida", "pan_deck": "PETG 100%, di piatto", "speaker_bracket": "PETG, di schiena, supporti sotto la tazza", "neck_coupler": "PETG 100%", "neck_tblock": "PETG 100%",
         "head_shell_main": "PLA azzurro pastello, apertura dietro sul piatto, supporti", "head_shell_back": "PLA azzurro pastello", "visor": "PETG trasparente fumé, 1,2 mm, 100% concentrico, di piatto sul vetro liscio (quella faccia va fuori)", "ear": "PLA corallo",
         "head_frame": "PETG 100%, piastra frontale sul piatto", "finger": "PETG 100%, di fianco (stampa 6 pezzi)", "finger_tip": "PETG 100%, di fianco (stampa 6 pezzi)", "finger_pad": "TPU 85A, sul piatto (stampa 12 pezzi)", "grip_gear_s": "PETG 100%, modulo 1, 12 denti", "grip_gear_a": "PETG 100%, modulo 1, due settori da 24 denti sullo stesso mozzo", "finger_b": "PETG 100%, di fianco: dito singolo con la fessura per il settore", "grip_gear_b": "PETG 100%, modulo 1, settore da 24 denti (nella fessura del mozzo del dito B)", "finger_pad_a": "TPU", "finger_pad_b": "TPU", "finger_pad_a0": "TPU", "finger_pad_a1": "TPU", "finger_pad_b0": "TPU", "finger_pad_b1": "TPU"}
def pnote(k):
    for c in CHIRAL:
        if k.startswith(c): return ("PETG, piastra sul piatto, 5 perimetri, 40% gyroid" if c == "shoulder_bracket" else
                                    "PETG, bordo inferiore sul piatto, 5 perimetri 40%" if c == "hand" else "PETG, piano di taglio sul piatto, 4 pareti 40%")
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
 ("Scheletro del busto", ["torso_plate", "shoulder_plate", "neck_bridge", "servo_shoulder", "servo_pan", "bearing_6800", "mpu6050", "speaker_28mm", "vl53l0x_front", "max98357a", "reg_6v", "cable_power", "cable_servo", "cable_neck_base", "screws"],
  "Lo scheletro porta tutto e il guscio della pancia è solo una copertura. Quattro pezzi stampati in PETG, con fori triangolari a reticolo: piastra base, due pareti, ponte del collo. 1) Inserti: scalda e affonda i 3 inserti in ottone M2.5 nel fondo di ogni parete. 2) Ogni servo spalla si avvita sulla sua parete con 4 viti M2×10 dall'interno. 3) Le due pareti si avvitano alla piastra base da sotto, 3 viti M2.5×10 per parete negli inserti. 4) Servo collo avvitato da sotto alla piastrina del ponte (2 viti M2); squadretta e giunto si montano dall'alto attraverso la sede; poi i due 6800ZZ con una goccia di epossidica sul diametro esterno. 5) Il ponte scende dall'alto nelle guide delle pareti e si avvita sopra di esse, 2 viti M2 per lato. 6) Piastra base sul telaio, 4 viti M3 negli inserti del telaio. Sulla piastra: i due regolatori, l'IMU e l'ampli sulle torrette (viti M2.5 autofilettanti); l'altoparlante entra a scatto nella tazza davanti (per toglierlo si allargano i 3 dentini con un cacciavite piccolo); il ToF frontale si avvita sulla linguetta sopra.", "6 inserti M2.5, 4 viti M3×8, 6 viti M2.5×10, 12 viti M2.5×6 autofilettanti, 8 viti M2×10, 6 viti M2×6, epossidica"),
 ("Guscio della pancia", ["belly_main", "belly_badge", "neck_collar"],
  "Il guscio è una copertura: si infila dall'alto sopra lo scheletro, le squadrette delle spalle passano dai fori laterali e la sede del collo esce dal foro in alto. Il collare corallo lo blocca con 2 viti M2 nella flangia della sede del collo. Per aprirlo bastano queste 2 viti (più le 4 del coperchio posteriore).", "2 viti M2×8"),
 ("Coperchio posteriore della pancia", ["belly_back", "bus_interface", "esp32s3", "cable_arm_base"],
  "Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sotto. Due canali half-duplex: UART1 → bus ST (STS3215 e STS3032), UART2 → bus SC (SCS0009). Ogni regolatore alimenta il suo lato. Per braccio bastano 4 fili: V+, GND, DATA-ST, DATA-SC.", "4 distanziali M2.5, 4 viti M2.5"),
 ("Collo", ["pan_horn", "neck_coupler", "neck_tube", "neck_collar", "neck_tblock", "tilt_horn", "tilt_pin", "cable_neck_tube"],
  "Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.", "2 viti M2×6, 2 grani M3×4, 1 inserto M3"),
 ("Testa", ["head_frame", "servo_tilt", "bearing_683", "display", "xiao", "camera", "antenna_ufl", "cable_head", "cable_display", "head_shell_main", "visor", "eye_", "cheek_", "smile", "ear_", "head_shell_back"],
  "Prima lo scheletro, che porta tutto: servo tilt avvitato con 2 viti M2 sulla guancia destra, 683ZZ nella sede della guancia sinistra. Display su 4 distanziali della piastra frontale (4 viti M2), XIAO sul ripiano con il microfono verso l'alto, camera nella tasca sopra il display. Monta lo scheletro sul collo: squadretta sul blocco a T con 2 viti M2, dal lato opposto la vite M3×14 passa nel 683 e si avvita nell'inserto del blocco a T. Il guscio è una copertura: si infila dal davanti, il display arriva a filo della finestra e 2 viti M2 da sotto lo fissano ai piedini dello scheletro. Visiera di acrilico fumé con biadesivo trasparente sul piano della faccia. Orecchie e antennina incollate, coperchio posteriore con 4 viti M2", "6 viti M2×8, biadesivo trasparente"),
 ("Pinze e polsi", ["hand_", "servo_grip", "grip_gear", "shaft_grip", "finger_", "cable_hand", "wrist_block", "servo_roll", "roll_horn"],
  "Pinza a tre dita su una lama, con i due servo affiancati. Avvita la squadretta del servo di rotazione (SCS0009) sotto il ponte del polso con 2 viti M2: il servo sta capovolto e il suo corpo gira insieme alla mano. Le alette del servo di rotazione si avvitano sulle due colonnine della lama (2 viti M2). Lo STS3032 sta coricato accanto: infila il corpo nella finestra della guancia e avvita le due alette sulla guancia (2 viti M2). Sull'uscita va il pignone da 12 denti (vite centrale del servo): sta al centro della mano, appena sopra la lama. Infila i due alberi (tondino M3): l'albero A passa nel primo dito, nel primo supporto, nel settore dentato, nel secondo supporto e nel secondo dito; l'albero B passa nel primo supporto a forcella, nel dito singolo con il suo settore dentato infilato nella fessura del mozzo, e nel secondo supporto. Fissa dita e settori agli alberi con una goccia di cianoacrilato, con il servo centrato (posizione 2048) e le dita aperte. Il settore A ingrana con il pignone sopra e con il settore B di lato: i due lati chiudono insieme e tutti gli ingranaggi stanno al centro, tra le dita. Le falangi in punta si montano sulle forcelle con un perno M1.6 (vite + dado autobloccante). La biella che piega la punta insieme alla prima falange arriva nella prossima versione. Incolla i cuscinetti di TPU sulle facce interne. Il cavo del bus scende dietro il ponte del polso con un'asola che permette ±90° di rotazione.", "per lato: 6 viti M2×6, tondino M3 da 27 mm (albero A) e 18 mm (albero B), 6 viti M1.6×10 + dadi, cianoacrilato"),
 ("Avambracci e braccia", ["forearm_", "servo_wrist", "horn_wrist", "upper_arm_", "servo_elbow", "horn_elbow", "horn_abd", "cable_arm_fore", "cable_arm_wrist", "cable_arm_upper"],
  "Gli STS3215 hanno due squadrette: quella con l'uscita e quella folle dietro. Ogni forcella si avvita su tutte e due con 4 viti M2.5: giunto rigido e senza gioco. Centra ogni servo (posizione 2048) prima di avvitare le forcelle. Avambraccio: le due metà si chiudono attorno alla parte alta del servo polso con 4 viti M2 nelle sue facce. Braccio: le due metà si chiudono attorno al servo gomito nello stesso modo; le gambe in alto vanno sulle squadrette del servo di apertura. I cavi passano in catena da un servo al successivo lungo il lato interno.", "per lato: 8 viti M2×6, 24 viti M2.5×6"),
 ("Spalle e montaggio braccia", ["horn_shoulder", "shoulder_bracket", "servo_abd", "cable_arm_loop"],
  "Staffa stampata in PETG. Avvita il servo di apertura tra le guance (4 viti M2 per guancia, il connettore esce dalla finestra dietro), poi la piastra della staffa sulla squadretta del servo spalla con 4 viti M2.5. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.", "per lato: 4 viti M2×6, 4 viti M2×10, 4 viti M2.5×12"),
 ("Cablaggio e prima accensione", [],
  "Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus ST: 1 collo, 2 testa, 3–6 braccio sinistro (spalla, apertura, gomito, polso), 7–10 destro, 11 pinza sinistra, 12 pinza destra. Bus SC: 21 rotazione sinistra, 22 rotazione destra. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, stima il peso dell'oggetto in mano dal carico di spalla e gomito e, se è pesante, lo porta vicino al corpo prima di muoversi; se un servo scalda, appoggia il braccio.", ""),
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
report['joints'] = {k: dict(parent=v[0], pivot=v[1], axis=v[2], **({'slide': SLIDE[k]} if k in SLIDE else {})) for k, v in JOINTS.items()}
report['poses'] = {k: {j: round(a, 2) for j, a in v.items()} for k, v in POSES.items()}
report['cables'] = CABLES
report['meta'] = {p['name']: [p['kind'], p.get('mat') or ''] for p in PARTS}   # viewer: made vs bought, material
json.dump(report, open(rp, "w", encoding="utf-8"), indent=1)
print(json.dumps({k: v for k, v in report.items() if k not in ('parts', 'joints', 'poses', 'bom_buy', 'interferences', 'meta')}, indent=1)[:6000])
print("interferences:", len(report.get('interferences', [])))
for i in report.get('interferences', []): print(" ", i)
print(f"done in {time.time() - t0:.0f}s")
