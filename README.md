# Bricio

Un piccolo robot cingolato economico per dare un corpo a un'intelligenza artificiale: si muove, vede, sente, parla, mostra emozioni e prende piccoli oggetti. Il "cervello" (visione, voce, LLM) gira su un server; a bordo c'è un ESP32 per riflessi e movimenti.

Questo repository contiene il modello CAD parametrico completo (CadQuery) della **versione 7, "braccia forti"**, con verifiche automatiche, i file da stampare, la distinta dei componenti e le istruzioni di montaggio. Le versioni precedenti restano in `out6/` / [`web/v6/`](web/v6/index.html) e `out5/` / [`web/v5/`](web/v5/index.html).

## In breve

| | |
|---|---|
| Dimensioni | circa 22 cm di altezza, 1657 g con cavi; tutte le parti meccaniche stampate piene (100%) |
| Trazione | 2 cingoli larghi 36 mm (69 maglie, appoggio 120 mm), 2 motoriduttori N20 1:150 con encoder, circa 25 cm/s, gradini fino a 34 mm |
| Braccia | 2 × 6 assi: spalla, apertura, gomito e polso su **STS3215** (16,5 kg·cm a 6 V), rotazione del polso su SCS0009, pinza su STS3032. Portata 209 mm. Staffa spalla stampata in PETG da 8,4 mm con fori triangolari |
| Pinza | mano a lama a tre dita articolate: un supporto centrale per le due dita, due supporti a forcella per il dito singolo. Servo di rotazione capovolto sotto la forcella del polso, affiancato allo STS3032 delle dita; pignone 12 denti e settori dentati da 24 (1:2), tutti al centro della mano tra le dita: il settore dell'albero A tra i suoi due supporti, il settore dell'albero B nella fessura del mozzo del dito singolo; denti a evolvente, il pignone gira con le dita, due falangi per dito con cuscinetti di TPU. Circa 12 N di stretta, apertura fino a 85° per lato, 112 mm in punta; ingranaggi a mezza luna piena da 7 mm |
| Senso del corpo | tutti i servo sono seriali con ritorno di posizione, carico e temperatura; bus ST (STS3215 + STS3032) e bus SC (SCS0009) |
| Scheletro e gusci | scheletro stampato in PETG con fori triangolari a reticolo. Busto in 4 pezzi: piastra base da 5 mm con la tazza dell'altoparlante, due pareti delle spalle da 4,6 mm con fazzoletti, ponte del collo con piastrina del servo e sede dei cuscinetti; pareti avvitate in inserti di ottone. Testa: telaio per servo, display, XIAO e camera. I gusci di pancia e testa sono coperture e si tolgono con 2 viti |
| Testa | display 2,4" ILI9341 dietro una visiera stampata in PETG trasparente fumé, XIAO ESP32S3 Sense (camera + microfono) |
| Sensori | flusso ottico PAA5100JE, encoder dei motori, 2 ToF (frontale e anti-caduta), IMU MPU6050, altoparlante con ampli I2S |
| Energia | 2S2P 18650 (43 Wh), circa 6 ore di uso normale; servo su 2 regolatori Pololu da 6 V 5,5 A, uno per lato |
| Costo | circa 388 € di componenti; 49 file da stampare (215 pezzi) |

## Contenuto

| Percorso | Cosa contiene |
|---|---|
| `v7_head.py`, `v7_body.py`, `v7_tail.py` | sorgenti del modello: parametri, geometria e giunti, verifiche e report. **Modifica questi.** |
| `bricio7_cad.py` | script completo, generato unendo i tre file sopra |
| `glb2json.py` | converte `bricio.glb` in `bricio.gltf.json` per il visualizzatore |
| `DISTINTA.md` | componenti da comprare (misure, interassi, prezzi), pezzi da stampare, passi di montaggio |
| `out7/*.stl` | i pezzi da stampare, uno per file (`_sx` / `_dx` = sinistro / destro) |
| `out7/bricio.glb` | il robot completo, apribile in qualsiasi visualizzatore 3D |
| `out7/report.json` | tutti i risultati: collisioni, stabilità, coppie, alimentazione, distinta, passi di montaggio |
| `out7/index.html` | visualizzatore interattivo: giunti, pose, comportamenti animati (saluto, palla, balletto, noia, rabbia, tocchi) in una stanza in scala vera con ombre, montaggio passo per passo, pezzi isolati, filtri per funzione |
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
- **Coppie (braccio teso in orizzontale):** con 50 g in mano la spalla ha margine 5,3×, l'apertura 5,2×, il gomito 9,2×, il polso 20×. Oggetto massimo con margine 2× sullo stallo: circa 292 g per mano (limite: apertura spalla); in continuo, a temperatura di lavoro, circa 208 g.
- **Stabilità:** a riposo ribalta a 24,8° avanti, 37,6° indietro, 31,8° di lato. Mostrando 50 g per mano alla camera: 19,5° avanti.
- **Rotazione sul posto:** con la base più lunga ogni motore deve dare circa 0,5 kg·cm sui 0,6 nominali; su moquette o gomma conviene girare con un piccolo raggio invece che sul posto.

## Da sapere prima di costruirlo

- **STS3215:** sedi costruite sul modello STEP ufficiale del braccio SO-ARM100. Usa la versione 7,4 V alimentata a 6 V (16,5 kg·cm invece di 19,5).
- **STS3032:** alette e fori sono modellati come l'MG90S, in attesa di un disegno ufficiale. Misura il servo prima di stampare testa e mano.
- **Display 2,4":** verifica sul modulo dove cade l'area attiva rispetto ai fori prima di tagliare la visiera.
- **Tutto stampato:** scheletro, staffe delle spalle e dita in PETG, punte delle dita in TPU, visiera in PETG trasparente fumé da 1,2 mm stampata di piatto sul vetro liscio.
- **Epossidica bicomponente:** serve in un punto solo, per bloccare i due 6800ZZ nella sede stampata del collo. Dove le viti fanno forza (pareti delle spalle sulla piastra base) ci sono inserti di ottone a caldo.
- **Non mischiare STS e SCS sullo stesso bus:** hanno protocolli diversi.
- **Testa girata di 90° con le braccia a riposo:** tienila entro −20°.

## Sistema di riferimento

X laterale (+ = sinistra del robot), Y avanti, Z in alto. Millimetri e grammi.
