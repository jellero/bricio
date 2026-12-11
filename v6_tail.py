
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
