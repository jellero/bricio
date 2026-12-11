
# ---------------------------------------------------------------- checks
def bb_overlap(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin)
ALLOWED = [("belly_back", "belly_main"), ("head_shell_back", "head_shell_main"), ("finger_a", "finger_b"), ("motor_clamp", "motor_"), ("bearing_mr105", "core"), ("ear_", "head_shell"), ("antenna", "head_shell"), ("visor", "head_shell"), ("spring_comp", "torso_plate"), ("neck_collar", "belly"), ("belly_badge", "belly")]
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
    servo_t = dict(sh=16.5, ab=16.5, el=16.5, wr=16.5)   # stall: STS3215 16.5 kg*cm at 6 V (Feetech datasheet; 19.5 at 7.4 V)
    spr = dict(sh=SPRING['F'] * SPRING['a'] / 9.81 * 100, ab=0.0, el=0.0, wr=0.0)   # gravity spring on the shoulder pitch, kg*cm at 90 deg
    tq = {j: dict(empty=round(torque(j, 0), 3), g50=round(torque(j, 50), 3), servo=servo_t[j], spring=round(spr[j], 2),
                  margin50=round(servo_t[j] / max(torque(j, 50) - spr[j], 0.01), 1),
                  max_obj_2x=round(((servo_t[j] / 2) - torque(j, 0) + spr[j]) * 10000 / (piv_z[j] - (W_Z - LG)), 0),
                  max_obj_cont=round((6.5 - torque(j, 0) + spr[j]) * 10000 / (piv_z[j] - (W_Z - LG)), 0)) for j in ("sh", "ab", "el", "wr")}
    grip_force = 4.5 / (R_PAD / 10) * 9.81                # STS3032 stall (4.5 kg*cm) at the pad centre
    report['arm'] = dict(dof=6, L1=L1, L2=L2, LG=round(LG, 1), reach=round(L1 + L2 + LG, 1), arm_mass_g=round(sum(x['m'] for x in apm), 1), torques=tq,
                         roll_torque_kgcm="< 0.05 (oggetto centrato)", grip_force_N=round(grip_force, 2),
                         grip_open_mm=round(2 * (PAD_IN + R_TIP * math.sin(math.radians(45))), 1), grip_cube_deg=round(GRIP_CUBE, 1),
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
 ("Molla a trazione Ø5, filo 0.8 mm inox, ≈0.5 N/mm", 2, "compensazione del peso del braccio (dentro la pancia)", 0.5, "corpo ≈16 mm + ganci", "precarico ≈15 N; filo Dyneema Ø1 dal gancio al perno", "da scegliere su catalogo molle", "spring_comp"),
 ("Vite a spalla M2.5 × 4 (perno della molla)", 2, "squadretta folle del servo spalla, a 7 mm dal centro", 0.2, "", "", "standard", "spring_pin"),
 ("Lamiera di alluminio 5052 spessore 2 mm", 1, "scheletro: piastra base, 2 pareti spalle, 2 staffe spalla (CNC, pieghe a 90°)", 18.0, "lastra 300 × 300 mm", "", "standard", "shoulder_bracket"),
 ("Blocchetto di alluminio 6061 30 × 30 × 15 mm", 1, "sede dei cuscinetti del collo, fresata al CNC", 3.0, "", "", "standard", "neck_housing"),
 ("Distanziali in nylon M2.5 × 4 mm", 12, "schede sulla piastra in alluminio", 0.1, "", "isolano le schede dall'alluminio", "standard", "torso_plate"),
 ("Acrilico fumé 2 mm", 1, "visiera, tagliata al CNC", 2.0, "72 × 52 mm, raggio 14", "biadesivo trasparente sul piano della faccia", "standard", "visor"),
 ("Vite M3 × 14 + inserto a caldo M3", 1, "perno tilt (6 mm nel blocco a T)", 0.15, "", "gira nel 683ZZ", "standard", "tilt_pin"),
 ("Grano M3 × 4", 2, "tubo collo: flangia e blocco a T", 0.05, "", "", "standard", "neck_tblock"),
 ("Vite M2 × 35 + dado M2", 4, "mano: perno dito B + chiusura coperchio", 0.1, "dado incassato", "", "standard", "bolt_m2x35"),
 ("Filamento 1.75 mm (spezzoni da 36 mm)", 2 * NL, "perni dei cingoli", 0.0, "", "", "standard", "link_"),
 ("Servo seriale Feetech STS3215 (versione 7.4 V)", 8, "2 spalle, 2 aperture, 2 gomiti, 2 polsi", 16.0, "45.2 × 24.7 × 35 mm, 55 g; 16.5 kg·cm stallo a 6 V (19.5 a 7.4 V), ≈6.5 continui", "doppia squadretta (uscita + folle), fori M2 sulle due facce; bus TTL, ritorno posizione (12 bit), carico, velocità, tensione, temperatura", "verificato (STEP ufficiale del braccio SO-ARM100)", "servo_elbow_sts3215"),
 ("Servo seriale Feetech STS3032", 4, "collo, testa, 2 pinze", 15.0, "23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V", "bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello", "misure da distributore: verificare alette e fori", "servo_pan"),
 ("Servo seriale Feetech SCS0009", 2, "2 rotazioni del polso", 9.0, "23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo", "fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione", "verificato (STEP ufficiale SC09)", "servo_roll"),
 ("Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori)", 1, "coperchio pancia", 2.0, "40 × 20 mm", "2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus ST (STS3215 + STS3032), bus SC (SCS0009)", "schema Feetech/Waveshare", "bus_interface"),
 ("ESP32-S3 Zero (Waveshare)", 1, "coperchio pancia", 4.5, "23.5 × 18 mm (24.8 con USB-C)", "bordi castellati, niente fori", "verificato", "esp32s3"),
 ("XIAO ESP32S3 Sense", 1, "testa", 14.0, "21 × 17.8 × 15 mm con scheda camera", "camera su flat", "verificato", "xiao"),
 ("Display 2.4\" ILI9341 240×320 (Waveshare)", 1, "faccia, dietro la visiera", 12.0, "70.5 × 43.3 mm, area attiva 48.96 × 36.72", "SPI 4 fili; posizione dell'area attiva sul modulo da controllare", "misure Waveshare", "display"),
 ("IMU MPU6050 (GY-521)", 1, "piastra base dello scheletro", 1.2, "≈ 20.5 × 15.5 mm", "2 fori Ø3", "verificato", "mpu6050"),
 ("Sensore di flusso ottico PAA5100JE (Pimoroni, versione near)", 1, "sotto il telaio, davanti alle batterie", 20.0, "24 × 24.5 × 5 mm", "SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine", "verificato (Pimoroni); posizione della lente da controllare sul pezzo", "optical_flow"),
 ("ToF VL53L0X", 2, "frontale e anti-caduta", 1.3, "13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU)", "2 fori M2", "verificato", "vl53l0x"),
 ("Ampli I2S MAX98357A", 1, "pancia", 1.5, "19.4 × 17.8 × 3 mm", "", "verificato", "max98357a"),
 ("Altoparlante 28 mm 8 Ω 1 W", 1, "pancia", 0.8, "Ø28 × 5 mm", "", "standard", "speaker"),
 ("Inserti a caldo M2/M2.5/M3 + viti (M2 × 6 per gli STS3215, M2.5 × 6 per le squadrette)", 110, "", 0.05, "", "", "standard", "screws"),
 ("Cavo siliconico + connettori JST/Dupont", 1, "vedi tabella cablaggio", 4.0, "", "", "", "cable_"),
 ("Filamento: PLA crema e corallo, PETG crema e grigio, TPU 95A", 1, "circa 750 g", 14.0, "", "", "", ""),
]
report['bom_buy'] = BOM
report['cost_eur'] = round(sum(r[1] * r[3] for r in BOM), 0)
PNOTE = {"core": "PETG, 4 pareti, 30% gyroid, fondo sul piatto", "core_tray": "PETG, piatto", "core_lid": "PETG o PLA crema, faccia sopra in basso",
         "motor_clamp": "PETG 100%", "spacer": "PETG 100%", "sprocket": "PETG 50%, di fianco", "idler": "PETG 50%, di fianco", "track_link": "TPU 95A, 4 pareti, a lotti da 25",
         "hubcap": "PLA corallo", "belly_main": "PLA crema, apertura dietro sul piatto, supporti", "belly_back": "PLA crema, faccia esterna sul piatto",
         "belly_badge": "PLA corallo", "neck_collar": "PLA corallo", "torso_plate": "alluminio 2 mm: taglio CNC della sagoma piana (torso_plate_piano.dxf)", "shoulder_plate": "alluminio 2 mm: taglio CNC (shoulder_plate_piano.dxf, specchiare per il destro), piega a 90° della linguetta in basso", "neck_housing": "alluminio 6061 fresato da blocco 30 × 30 × 15 mm: sede dei 6800ZZ a h7, fori M2", "pan_deck": "PETG 100%, di piatto", "speaker_bracket": "PETG, di schiena, supporti sotto la tazza", "neck_coupler": "PETG 100%", "neck_tblock": "PETG 100%",
         "head_shell_main": "PLA crema, apertura dietro sul piatto, supporti", "head_shell_back": "PLA crema", "visor": "acrilico fumé 2 mm: taglio CNC della sagoma e del foro, bordi lucidati", "ear": "PLA corallo",
         "antenna": "PLA corallo", "head_frame": "PETG 100%, piastra frontale sul piatto", "finger_a": "PETG 100%, di piatto (ingranaggio a settore)", "finger_b": "PETG 100%, di piatto (ingranaggio a settore)", "finger_pad_a": "TPU", "finger_pad_b": "TPU", "finger_pad_a0": "TPU", "finger_pad_a1": "TPU", "finger_pad_b0": "TPU", "finger_pad_b1": "TPU"}
def pnote(k):
    for c in CHIRAL:
        if k.startswith("hand_spacer"): return "PLA 100%, in piedi"
        if k.startswith("hand_cover"): return "PLA, faccia esterna sul piatto"
        if k.startswith(c): return ("alluminio 5052 2 mm: taglio CNC della sagoma piana (shoulder_bracket_piano.dxf), poi piega a U" if c == "shoulder_bracket" else
                                    "PLA, piano di taglio sul piatto, 4 pareti 25%" if c == "hand" else "PETG, piano di taglio sul piatto, 4 pareti 40%")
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
 ("Scheletro del busto", ["torso_plate", "speaker_bracket", "shoulder_plate", "pan_deck", "neck_housing", "servo_shoulder", "servo_pan", "spring_comp", "bearing_6800", "mpu6050", "speaker_28mm", "vl53l0x_front", "max98357a", "reg_6v", "cable_power", "cable_servo", "cable_neck_base", "screws"],
  "Lo scheletro porta tutto, il guscio della pancia niente. Piastra base in alluminio sul telaio con 4 viti M3 negli inserti. Sopra: i due regolatori, uno per lato, l'IMU e l'ampli su distanziali in nylon M2.5 (l'alluminio conduce); il supporto stampato dell'altoparlante con 4 viti M2 da sotto: l'altoparlante entra a scatto nella tazza (3 dentini sul bordo; per toglierlo si allargano con un cacciavite piccolo), il ToF frontale si avvita sulla linguetta sopra. Pareti in alluminio: ogni servo spalla si avvita sulla sua parete con 4 viti M2 nella faccia posteriore; tra le pareti la piastra stampata del servo collo (2 viti M2 per lato) e in alto la sede in alluminio dei due 6800ZZ (1 vite M2 per lato). Le linguette delle pareti si avvitano alla piastra base con 2 viti M3 e dado per lato. Molle: gancio basso nell'aggancio del telaio, filo Dyneema dal gancio alto al perno a spalla avvitato nella squadretta folle del servo spalla (perno in alto con il braccio giù).", "8 viti M3×8 (4 con dado), 18 viti M2×6, 2 viti a spalla M2.5, 12 distanziali in nylon M2.5"),
 ("Guscio della pancia", ["belly_main", "belly_badge", "neck_collar"],
  "Il guscio non regge niente: si infila dall'alto sopra lo scheletro, le squadrette delle spalle passano dai fori laterali e la sede del collo esce dal foro in alto. Il collare corallo lo blocca con 2 viti M2 nella flangia della sede del collo. Per aprirlo bastano queste 2 viti (più le 4 del coperchio posteriore).", "2 viti M2×8"),
 ("Coperchio posteriore della pancia", ["belly_back", "bus_interface", "esp32s3", "cable_arm_base"],
  "Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sotto. Due canali half-duplex: UART1 → bus ST (STS3215 e STS3032), UART2 → bus SC (SCS0009). Ogni regolatore alimenta il suo lato. Per braccio bastano 4 fili: V+, GND, DATA-ST, DATA-SC.", "4 distanziali M2.5, 4 viti M2.5"),
 ("Collo", ["pan_horn", "neck_coupler", "neck_tube", "neck_collar", "neck_tblock", "tilt_horn", "tilt_pin", "cable_neck_tube"],
  "Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.", "2 viti M2×6, 2 grani M3×4, 1 inserto M3"),
 ("Testa", ["head_frame", "servo_tilt", "bearing_683", "display", "xiao", "camera", "antenna_ufl", "cable_head", "cable_display", "head_shell_main", "visor", "eye_", "cheek_", "smile", "ear_", "antenna", "head_shell_back"],
  "Prima lo scheletro, che porta tutto: servo tilt avvitato con 2 viti M2 sulla guancia destra, 683ZZ nella sede della guancia sinistra. Display su 4 distanziali della piastra frontale (4 viti M2), XIAO sul ripiano con il microfono verso l'alto, camera nella tasca sopra il display. Monta lo scheletro sul collo: squadretta sul blocco a T con 2 viti M2, dal lato opposto la vite M3×14 passa nel 683 e si avvita nell'inserto del blocco a T. Il guscio non regge niente: si infila dal davanti, il display arriva a filo della finestra e 2 viti M2 da sotto lo fissano ai piedini dello scheletro. Visiera di acrilico fumé con biadesivo trasparente sul piano della faccia. Orecchie e antennina incollate, coperchio posteriore con 4 viti M2", "6 viti M2×8, biadesivo trasparente"),
 ("Pinze e polsi", ["hand_", "servo_grip", "grip_horn", "finger_", "bolt_m2x35", "cable_hand", "wrist_block", "servo_roll", "roll_horn"],
  "Pinza: il servo pinza (STS3032) entra nel corpo mano dal lato aperto e si avvita con 2 viti M2 sulle due linguette (alto e barra sotto). Tre dita a punta tonda: un pollice sul dito A che chiude tra le due punte del dito B, ognuna con il suo gommino. Tiene fermi anche oggetti tondi e, chiudendo del tutto, prende anche cose sottili. Centra il servo, chiudi le dita, poi infila il dito A sull'albero: la squadretta a un braccio sta incassata nel dito, fissala con la vite centrale. Il dito B gira sulla vite M2×35 con il distanziale; i settori dentati devono ingranare con le dita chiuse. Chiudi il coperchio interno (il perno corto entra nel foro del dito A) con le due viti M2×35 (dadi incassati). Il servo di rotazione entra nel blocco polso con l'uscita in basso, 2 viti M2 sulle linguette (sono sulla giunzione: tengono anche le due metà). La mano si avvita alla squadretta di rotazione con 2 viti M2 + la vite centrale. Il cavo del bus esce di lato dalla mano e rientra nel polso: lascia un'asola che permetta ±90°.", "per lato: 2 viti M2×35 + dadi, 6 viti M2×6, squadrette dei servo"),
 ("Avambracci e braccia", ["forearm_", "servo_wrist", "horn_wrist", "upper_arm_", "servo_elbow", "horn_elbow", "horn_abd", "cable_arm_fore", "cable_arm_wrist", "cable_arm_upper"],
  "Gli STS3215 hanno due squadrette: quella con l'uscita e quella folle dietro. Ogni forcella si avvita su tutte e due con 4 viti M2.5, quindi niente perni stampati. Centra ogni servo (posizione 2048) prima di avvitare le forcelle. Avambraccio: le due metà si chiudono attorno alla parte alta del servo polso con 4 viti M2 nelle sue facce. Braccio: le due metà si chiudono attorno al servo gomito nello stesso modo; le gambe in alto vanno sulle squadrette del servo di apertura. I cavi passano in catena da un servo al successivo lungo il lato interno.", "per lato: 8 viti M2×6, 24 viti M2.5×6"),
 ("Spalle e montaggio braccia", ["horn_shoulder", "spring_pin", "shoulder_bracket", "servo_abd", "cable_arm_loop"],
  "Staffa: taglia la sagoma piana dalla lamiera di alluminio da 2 mm (file DXF), sbava, piega le due guance a 90° in morsa. Avvita il servo di apertura tra le guance (4 viti M2 per guancia, il connettore esce dalla finestra dietro), poi la piastra della staffa sulla squadretta del servo spalla con 4 viti M2.5. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.", "per lato: 8 viti M2×6, 4 viti M2.5×6"),
 ("Cablaggio e prima accensione", [],
  "Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus ST: 1 collo, 2 testa, 3–6 braccio sinistro (spalla, apertura, gomito, polso), 7–10 destro, 11 pinza sinistra, 12 pinza destra. Bus SC: 21 rotazione sinistra, 22 rotazione destra. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, stima il peso dell'oggetto in mano dal carico di spalla e gomito e, se è pesante, lo porta vicino al corpo prima di muoversi; se un servo scalda, appoggia il braccio.", ""),
]
report['steps'] = [dict(title=a, parts=b, text=c, hw=d) for a, b, c, d in STEPS]
# ---------------------------------------------------------------- exports
for p in PARTS:
    if p['export']:
        cq.exporters.export(cq.Workplane().add(p['shape']), os.path.join(OUT, p['export'] + ".stl"), tolerance=0.03, angularTolerance=0.15)
cq.exporters.export(cq.Workplane().add(LINK), os.path.join(OUT, "track_link.stl"), tolerance=0.02, angularTolerance=0.1)
def bracket_flat():
    """flat pattern of the left shoulder bracket (mirror for the right one): plate in the middle, cheeks unfolded to +-Y; bends on the plate edges."""
    xp0, xp1 = BE['w'] / 2 + 0.6, BE['w'] / 2 + 2.6; yc1 = ST_T + 2.05
    Lc = (X_AB + ST_W + 1.0) - xp1 + 1.0                                      # cheek length beyond the plate + bend allowance (2 mm sheet, inner radius 2)
    u = lambda x: yc1 + (x - xp1) + 1.0                                        # x on a cheek -> distance from the plate centre line
    sl = box(-yc1, yc1, SH['z'] - 13.0, SH['z'] + 37.0, 0, 2)
    for sy in (-1, 1):
        sl = sl.union(box(sy * yc1, sy * (yc1 + Lc), SH['z'] + 4.0, SH['z'] + 37.0, 0, 2))
        sl = sl.cut(cylZ(10.6, -1, 3, sy * u(X_AB), SH['z']))
        for l in (st['holes_f'] if sy > 0 else st['holes_b']):
            for dx in (-st['hw'], st['hw']): sl = sl.cut(cylZ(1.1, -1, 3, sy * u(X_AB + dx), SH['z'] + l))
    sl = sl.cut(box(-u(X_AB - 9.8), -u(X_AB + 9.8), SH['z'] + st['conn'][0] - 0.8, SH['z'] + st['conn'][1] + 0.8, -1, 3))
    for a in range(4):
        sl = sl.cut(cylZ(1.35, -1, 3, 7.0 * math.cos(math.radians(45 + 90 * a)), SH['z'] + 7.0 * math.sin(math.radians(45 + 90 * a))))
    sl = sl.cut(cylZ(2.2, -1, 3, 0, SH['z']))
    return sl.translate((0, -SH['z'], 0))
def flat_dxf(solid_wp, name):
    try: cq.exporters.export(cq.Workplane("XY").add(solid_wp.faces("<Z").val()), os.path.join(OUT, name))
    except Exception as e: print("dxf export failed:", name, e)
flat_dxf(torso_plate(), "torso_plate_piano.dxf")
def side_plate_flat():   # left side plate unfolded: (Y, Z) outline in the XY plane, flange below the bend line (2 mm sheet, inner radius 2)
    prof = box(-20.8, 8.0, TB_Z[1] + 0.05 - (20.0 - SP_X - SP_T) + 1.0, 112.6, 0, 2)
    prof = prof.cut(cylZ(10.8, -1, 3, SH['y'], SH['z'])).cut(box(SH['y'] - st['conn'][1] - 0.6, SH['y'] - st['conn'][0] + 0.6, SH['z'] - st['conn'][2] - 0.6, SH['z'] + st['conn'][2] + 0.6, -1, 3))
    for l in st['holes_b']:
        for dz in (-st['hw'], st['hw']): prof = prof.cut(cylZ(1.1, -1, 3, SH['y'] - l, SH['z'] + dz))
    for py, pz in ((-15.0, 92.0), (-6.5, 92.0), (-16.4, 106.3)): prof = prof.cut(cylZ(1.1, -1, 3, py, pz))
    for py in (-15.0, 3.0): prof = prof.cut(cylZ(1.7, -1, 3, py, TB_Z[1] - 4.4))
    return prof
flat_dxf(side_plate_flat(), "shoulder_plate_piano.dxf")
try:
    cq.exporters.export(cq.Workplane("XY").add(bracket_flat().faces("<Z").val()), os.path.join(OUT, "shoulder_bracket_piano.dxf"))
except Exception as e: print("dxf export failed:", e)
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
report['meta'] = {p['name']: [p['kind'], p.get('mat') or ''] for p in PARTS}   # viewer: made vs bought, material
json.dump(report, open(rp, "w", encoding="utf-8"), indent=1)
print(json.dumps({k: v for k, v in report.items() if k not in ('parts', 'joints', 'poses', 'bom_buy', 'interferences', 'meta')}, indent=1)[:6000])
print("interferences:", len(report.get('interferences', [])))
for i in report.get('interferences', []): print(" ", i)
print(f"done in {time.time() - t0:.0f}s")
