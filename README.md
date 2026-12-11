# Bricio

Un piccolo robot cingolato economico per dare un corpo a un'intelligenza artificiale: si muove, vede, sente, parla, mostra emozioni e prende piccoli oggetti. Il "cervello" (visione, voce, LLM) gira su un server; a bordo c'è un ESP32 per riflessi e movimenti.

Questo repository contiene il modello CAD parametrico completo (CadQuery) della **versione 6, "senso del corpo"**, con verifiche automatiche, i file da stampare, la distinta dei componenti e le istruzioni di montaggio. La versione 5 (servo economici senza ritorno) resta in `out5/` e in [`web/v5/`](web/v5/index.html).

## In breve

| | |
|---|---|
| Dimensioni | circa 20 cm di altezza, 1060 g con cavi |
| Trazione | 2 cingoli larghi 36 mm (58 maglie, appoggio 88 mm), 2 motoriduttori N20 1:150 con encoder, circa 25 cm/s, gradini fino a 34 mm |
| Braccia | 2 × 6 assi (spalla su/giù, apertura laterale, gomito, polso, rotazione, pinza a due dita), portata 170 mm, circa 77 g per mano con margine 2× |
| Senso del corpo | 14 servo seriali Feetech con ritorno di posizione, carico e temperatura: STS3032 su collo, testa, spalle, aperture, gomiti; SCS0009 su polsi, rotazioni, pinze. Due bus separati |
| Testa | display 2" con occhi animati, XIAO ESP32S3 Sense (camera + microfono), collo pan/tilt su cuscinetti e tubo in alluminio |
| Sensori | flusso ottico PAA5100JE sotto il telaio (spostamento vero sul pavimento), encoder dei motori, 2 ToF (frontale e anti-caduta), IMU MPU6050, altoparlante con ampli I2S |
| Energia | 2S2P 18650 (43 Wh), circa 6–7 ore di uso normale; servo su 2 regolatori Pololu da 6 V 5,5 A |
| Costo | circa 326 € di componenti, 46 file STL (189 pezzi) |

## Contenuto

| Percorso | Cosa contiene |
|---|---|
| `v6_head.py`, `v6_body.py`, `v6_tail.py` | sorgenti del modello: parametri, geometria e giunti, verifiche e report. **Modifica questi.** |
| `bricio6_cad.py` | script completo, generato unendo i tre file sopra |
| `glb2json.py` | converte `bricio.glb` in `bricio.gltf.json` per il visualizzatore |
| `DISTINTA.md` | componenti da comprare (misure, interassi, prezzi), pezzi da stampare, 13 passi di montaggio |
| `out6/*.stl` | i pezzi da stampare, uno per file (`_sx` / `_dx` = sinistro / destro) |
| `out6/bricio.glb` | il robot completo, apribile in qualsiasi visualizzatore 3D |
| `out6/report.json` | tutti i risultati: collisioni, stabilità, coppie, alimentazione, distinta, passi di montaggio |
| `out6/index.html` | visualizzatore interattivo: giunti, pose, montaggio passo per passo, pezzi isolati |
| `web/index.html` | **la pagina completa in un solo file**: modello 3D e dati incorporati, si apre con un doppio clic |
| `mkweb.py` | rigenera `web/index.html` da `out6/` (`python mkweb.py out5 web/v5/index.html` per la v5) |

## Vedere la pagina

**Online:** https://jellero.github.io/bricio/web/

Oppure scarica [`web/index.html`](web/index.html) e aprilo con un doppio clic: contiene tutto (modello 3D, verifiche, distinta, montaggio passo per passo). Serve solo la connessione a internet per la libreria three.js. Il file pesa circa 23 MB.

## Come rigenerarlo

```bash
pip install cadquery
cat v6_head.py v6_body.py v6_tail.py > bricio6_cad.py
python bricio6_cad.py              # modello + tutte le verifiche (circa 40 minuti)
GLB_ONLY=1 python bricio6_cad.py   # solo modello e STL, riusa report.json
python glb2json.py out6
python mkweb.py                    # pagina completa in web/index.html
```

Per il visualizzatore serve un server locale (il browser non carica i file da `file://`):

```bash
cd out6 && python -m http.server 8765
# apri http://localhost:8765/index.html
```

## Verifiche (ultima esecuzione)

- **Collisioni:** 0 tra 312 pezzi in tutte le 11 pose (riposo, presa, presa ruotata, mostra, saluta ×2, braccia su, braccia aperte, abbraccio, testa su, testa giù), viti, perni e squadrette comprese.
- **Stabilità:** a riposo ribalta a 21° avanti, 32° indietro, 35° di lato. Caso peggiore, 50 g per mano all'altezza della camera: 14° avanti.
- **Coppie (a stallo):** spalla e apertura margine 2,5× con 50 g in mano, gomito 4×, polso 3,6×. La coppia continua dell'STS3032 (1,5 kg·cm) è sotto quella che serve a braccio teso con 50 g (1,8): va bene per qualche secondo; il firmware legge la temperatura e appoggia il braccio.
- **Fissaggi:** ogni giunto ha perno, squadretta e viti modellati.

## Da sapere prima di costruirlo

- **STS3032:** non esiste un disegno ufficiale scaricabile; alette e fori sono modellati come l'MG90S (le misure del distributore coincidono). Misura il servo prima di stampare braccia e pancia.
- **SCS0009:** sedi costruite sul modello STEP ufficiale (Waveshare SC09).
- **Non mischiare STS e SCS sullo stesso bus:** hanno protocolli diversi. Bus A e bus B hanno ognuno il suo regolatore e il suo canale dell'ESP32.
- **Flusso ottico:** controlla sul pezzo dove sta la lente del PAA5100JE e sposta la finestra nel fondo se serve.
- **Testa girata di 90°:** non inclinarla oltre −30° con le braccia a riposo.

## Sistema di riferimento

X laterale (+ = sinistra del robot), Y avanti, Z in alto. Millimetri e grammi.
