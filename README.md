# Bricio

Un piccolo robot cingolato economico per dare un corpo a un'intelligenza artificiale: si muove, vede, sente, parla, mostra emozioni e prende piccoli oggetti. Il "cervello" (visione, voce, LLM) gira su un server; a bordo c'è un ESP32 per riflessi e movimenti.

Questo repository contiene il modello CAD parametrico completo (CadQuery) della **versione 7, "braccia forti"**, con verifiche automatiche, i file da stampare e da fresare, la distinta dei componenti e le istruzioni di montaggio. Le versioni precedenti restano in `out6/` / [`web/v6/`](web/v6/index.html) e `out5/` / [`web/v5/`](web/v5/index.html).

## In breve

| | |
|---|---|
| Dimensioni | circa 22 cm di altezza, 1570 g con cavi |
| Trazione | 2 cingoli larghi 36 mm (69 maglie, appoggio 120 mm), 2 motoriduttori N20 1:150 con encoder, circa 25 cm/s, gradini fino a 34 mm |
| Braccia | 2 × 6 assi: spalla, apertura, gomito e polso su **STS3215** (16,5 kg·cm a 6 V), rotazione del polso su SCS0009, pinza su STS3032. Portata 209 mm. Molla di compensazione sulla spalla, staffa spalla in alluminio 2 mm (CNC) |
| Pinza | 3 dita (pollice contro due) a punta tonda con gommini, circa 18 N per dito, apertura 46 mm |
| Senso del corpo | tutti i servo sono seriali con ritorno di posizione, carico e temperatura; bus ST (STS3215 + STS3032) e bus SC (SCS0009) |
| Scheletro e gusci | busto: piastra base e pareti delle spalle in alluminio 2 mm (CNC), sede del collo in alluminio fresato; testa: scheletro in PETG. Portano servo, cuscinetti, elettronica, altoparlante, sensori, display, camera. I gusci di pancia e testa non sono strutturali e si tolgono con 2 viti |
| Testa | display 2,4" ILI9341 dietro una visiera in acrilico fumé (CNC), XIAO ESP32S3 Sense (camera + microfono) |
| Sensori | flusso ottico PAA5100JE, encoder dei motori, 2 ToF (frontale e anti-caduta), IMU MPU6050, altoparlante con ampli I2S |
| Energia | 2S2P 18650 (43 Wh), circa 6 ore di uso normale; servo su 2 regolatori Pololu da 6 V 5,5 A, uno per lato |
| Costo | circa 408 € di componenti; 51 file da stampare o fresare (217 pezzi) |

## Contenuto

| Percorso | Cosa contiene |
|---|---|
| `v7_head.py`, `v7_body.py`, `v7_tail.py` | sorgenti del modello: parametri, geometria e giunti, verifiche e report. **Modifica questi.** |
| `bricio7_cad.py` | script completo, generato unendo i tre file sopra |
| `glb2json.py` | converte `bricio.glb` in `bricio.gltf.json` per il visualizzatore |
| `DISTINTA.md` | componenti da comprare (misure, interassi, prezzi), pezzi da stampare, passi di montaggio |
| `out7/*.stl`, `out7/*.dxf` | i pezzi da stampare, uno per file (`_sx` / `_dx` = sinistro / destro); `shoulder_bracket_piano.dxf` è la sagoma piana della staffa spalla per il CNC |
| `out7/bricio.glb` | il robot completo, apribile in qualsiasi visualizzatore 3D |
| `out7/report.json` | tutti i risultati: collisioni, stabilità, coppie, alimentazione, distinta, passi di montaggio |
| `out7/index.html` | visualizzatore interattivo: giunti, pose, comportamenti animati (saluto, palla, balletto, noia, rabbia, tocchi), montaggio passo per passo, pezzi isolati |
| `web/index.html` | **la pagina completa in un solo file**: modello 3D e dati incorporati, si apre con un doppio clic |
| `mkweb.py` | rigenera `web/index.html` da `out7/` (`python mkweb.py out6 web/v6/index.html` per la v6) |

## Vedere la pagina

**Online:** https://jellero.github.io/bricio/web/

Oppure scarica [`web/index.html`](web/index.html) e aprilo con un doppio clic: contiene tutto (modello 3D, verifiche, distinta, montaggio passo per passo). Serve solo la connessione a internet per la libreria three.js. Il file pesa circa 23 MB.

## Come rigenerarlo

```bash
pip install cadquery
cat v7_head.py v7_body.py v7_tail.py > bricio7_cad.py
python bricio7_cad.py              # modello + tutte le verifiche (circa 25 minuti)
GLB_ONLY=1 python bricio7_cad.py   # solo modello e STL, riusa report.json
python glb2json.py out7
python mkweb.py out7               # pagina completa in web/index.html
```

Per il visualizzatore serve un server locale (il browser non carica i file da `file://`):

```bash
cd out7 && python -m http.server 8765
# apri http://localhost:8765/index.html
```

## Verifiche (ultima esecuzione)

- **Collisioni:** 0 tra 340 pezzi in tutte le 11 pose (riposo, presa, presa ruotata, mostra, saluta ×2, braccia su, braccia aperte, abbraccio, testa su, testa giù), viti, squadrette, molle e scheletro della testa compresi.
- **Coppie (braccio teso in orizzontale):** con 50 g in mano la spalla ha margine 10,8× (la molla toglie 1,36 kg·cm), l'apertura 5,5×, il gomito 9,8×, il polso 21×. Oggetto massimo con margine 2× sullo stallo: circa 300 g per mano (limite: apertura spalla); in continuo, senza scaldare, circa 220 g.
- **Stabilità:** a riposo ribalta a 26° avanti, 37° indietro, 32° di lato. Mostrando 50 g per mano alla camera: 19,5° avanti. In piano si ribalterebbe solo con circa 300 g per mano a braccia tese, cioè quanto reggono i servo.
- **Rotazione sul posto:** con la base più lunga ogni motore deve dare circa 0,5 kg·cm sui 0,6 nominali; su moquette o gomma conviene girare con un piccolo raggio invece che sul posto.

## Da sapere prima di costruirlo

- **STS3215:** sedi costruite sul modello STEP ufficiale del braccio SO-ARM100. Usa la versione 7,4 V alimentata a 6 V (16,5 kg·cm invece di 19,5).
- **STS3032:** non esiste un disegno ufficiale scaricabile; alette e fori sono modellati come l'MG90S. Misura il servo prima di stampare testa e mano.
- **Display 2,4":** verifica sul modulo dove cade l'area attiva rispetto ai fori prima di tagliare la visiera.
- **Pezzi in alluminio:** sagome piane in `out7/*_piano.dxf` (staffa spalla e parete spalla sono per il lato sinistro, specchiale per il destro). Piega con raggio interno 2 mm. Le schede vanno su distanziali in nylon: l'alluminio conduce.
- **Non mischiare STS e SCS sullo stesso bus:** hanno protocolli diversi.
- **Testa girata di 90° con le braccia a riposo:** non inclinarla oltre −20°.

## Sistema di riferimento

X laterale (+ = sinistra del robot), Y avanti, Z in alto. Millimetri e grammi.
