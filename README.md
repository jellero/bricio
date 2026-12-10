# Bricio

Un piccolo robot cingolato economico per dare un corpo a un'intelligenza artificiale: si muove, vede, sente, parla, mostra emozioni e prende piccoli oggetti. Il "cervello" (visione, voce, LLM) gira su un server; a bordo c'è un ESP32 per riflessi e movimenti.

Questo repository contiene il modello CAD parametrico completo (CadQuery) della **versione 5**, con verifiche automatiche, i file da stampare, la distinta dei componenti e le istruzioni di montaggio.

## In breve

| | |
|---|---|
| Dimensioni | circa 20 cm di altezza, 935 g con cavi |
| Trazione | 2 cingoli larghi 36 mm, 2 motoriduttori N20 1:150 con encoder, circa 25 cm/s, gradini fino a 34 mm |
| Braccia | 2 × 6 assi (spalla su/giù, apertura laterale, gomito, polso, rotazione, pinza a due dita), portata 157 mm, circa 38 g per mano con margine 2× |
| Testa | display 2" con occhi animati, XIAO ESP32S3 Sense (camera + microfono), collo pan/tilt su cuscinetti e tubo in alluminio |
| Sensori | 2 ToF anti-caduta, IMU MPU6050, altoparlante con ampli I2S |
| Energia | 2S2P 18650 (43 Wh), circa 6–7 ore di uso normale |
| Costo | circa 125 € di componenti, 46 file STL (181 pezzi) |

## Contenuto

| Percorso | Cosa contiene |
|---|---|
| `v5_head.py`, `v5_body.py`, `v5_tail.py` | sorgenti del modello: parametri, geometria e giunti, verifiche e report. **Modifica questi.** |
| `bricio5_cad.py` | script completo, generato unendo i tre file sopra |
| `glb2json.py` | converte `bricio.glb` in `bricio.gltf.json` per il visualizzatore |
| `DISTINTA.md` | componenti da comprare (misure, interassi, prezzi), pezzi da stampare, 13 passi di montaggio |
| `out5/*.stl` | i pezzi da stampare, uno per file (`_sx` / `_dx` = sinistro / destro) |
| `out5/bricio.glb` | il robot completo, apribile in qualsiasi visualizzatore 3D |
| `out5/report.json` | tutti i risultati: collisioni, stabilità, coppie, alimentazione, distinta, passi di montaggio |
| `out5/index.html` | visualizzatore interattivo: giunti, pose, montaggio passo per passo, pezzi isolati |
| `web/index.html` | **la pagina completa in un solo file**: modello 3D e dati incorporati, si apre con un doppio clic |
| `mkweb.py` | rigenera `web/index.html` da `out5/` |

## Vedere la pagina

**Online:** https://jellero.github.io/bricio/web/

Oppure scarica [`web/index.html`](web/index.html) e aprilo con un doppio clic: contiene tutto (modello 3D, verifiche, distinta, montaggio passo per passo). Serve solo la connessione a internet per la libreria three.js. Il file pesa circa 19 MB.

## Come rigenerarlo

```bash
pip install cadquery
cat v5_head.py v5_body.py v5_tail.py > bricio5_cad.py
python bricio5_cad.py              # modello + tutte le verifiche (circa 30 minuti)
GLB_ONLY=1 python bricio5_cad.py   # solo modello e STL, riusa report.json
python glb2json.py out5
python mkweb.py                    # pagina completa in web/index.html
```

Per il visualizzatore serve un server locale (il browser non carica i file da `file://`):

```bash
cd out5 && python -m http.server 8765
# apri http://localhost:8765/index.html
```

## Verifiche (ultima esecuzione)

- **Collisioni:** 0 in tutte le 11 pose (riposo, presa, presa ruotata, mostra, saluta ×2, braccia su, braccia aperte, abbraccio, testa su, testa giù).
- **Stabilità:** a riposo ribalta a 21° avanti, 31° indietro, 38° di lato. Caso peggiore, 50 g per mano all'altezza della camera: 14° avanti.
- **Fissaggi:** ogni giunto ha perno, squadretta e viti modellati (pinza a presa diretta con settori dentati, perni stampati con vite su gomito e polso, linguette per tutti i servo).
- **Coppie:** spalla, apertura e polso margine 1,7× con 50 g in mano, gomito 2,8×.

## Da sapere prima di costruirlo

- **Misura con il calibro** prima di stampare le sedi: interasse dei fori MG90S (circa 28 mm), fori del PCA9685 e del display, denti delle squadrette in alluminio. I cloni variano; in `DISTINTA.md` sono segnati "da misurare".
- **Alimentazione dei servo:** i due MP1584 a 6 V danno circa 3,6 A continui, quindi per ora non più di 3–4 servo in movimento insieme. È previsto di sostituirli con un unico convertitore da 8–10 A. La batteria regge molto di più. Controlla che la protezione 2S che usi regga almeno 10 A in scarica.
- **Testa girata di 90°:** non inclinarla oltre −30°, altrimenti tocca il polso sinistro con le braccia a riposo.

## Sistema di riferimento

X laterale (+ = sinistra del robot), Y avanti, Z in alto. Millimetri e grammi.
