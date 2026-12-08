# Bricio v5: distinta, stampa e montaggio

Generato da `out5/report.json` (output di `bricio5_cad.py`). Prezzi indicativi da venditori online economici, dicembre 2026.

## Da comprare

| Componente | Q.tà | Dove | Misure reali | Fori / interfaccia | Verifica | ≈ € |
|---|---:|---|---|---|---|---:|
| Cella 18650 3000 mAh | 4 | pacco 2S2P nel telaio | Ø18.4 × 65.2 mm, 47 g | linguette a nichel saldate a punti | standard | 10.0 |
| BMS/caricatore 2S IP2326 15 W USB-C | 1 | ripiano telaio | ≈ 31 × 20 × 5 mm | piazzole B+ BM B-, uscita | dimensioni variano per venditore: misurare | 2.0 |
| Interruttore a slitta SS-12F15 | 1 | retro telaio | ≈ 10 × 6 × 5 mm | 2 fori M2 a 15 mm | da misurare | 0.2 |
| Modulo MP1584EN | 3 | 1 a 5 V (telaio), 2 a 6 V (pancia) | 22 × 17 × 4 mm | piazzole IN+ IN- OUT+ OUT-; 3 A max, 1.8 A continui | verificato | 1.8 |
| Motoriduttore N20 1:150 6 V con encoder | 2 | telaio | riduttore 10 × 12 × 9 mm, lungh. totale max 32.5 mm, albero D Ø3 × 10 | 2 fori M1.6 a 9 mm sul frontale | verificato (disegno Pololu) | 11.0 |
| Driver TB6612FNG | 1 | ripiano telaio | 20.3 × 15.2 mm | passo 2.54 | verificato (Pololu) | 1.5 |
| Giunto rigido 3 → 5 mm | 2 | albero motore → pignone | Ø10 (taglio a Ø5 nel modello) × 15 mm | 2 grani M3 | da scegliere: diametro esterno 5 mm | 1.6 |
| Cuscinetto MR105ZZ | 2 | parete telaio | 5 × 10 × 4 mm | ISO | standard | 0.8 |
| Cuscinetto 624ZZ | 12 | ruote folli | 4 × 13 × 5 mm | ISO | standard | 3.0 |
| Vite M4 × 50 + dado autobloccante | 6 | assi ruote folli |  |  | standard | 1.2 |
| Cuscinetto 6800ZZ | 2 | collo | 10 × 19 × 5 mm | ISO | standard | 1.0 |
| Tubo alluminio 10 × 8 mm | 1 | collo, 55 mm | Ø10 / Ø8 |  | standard | 1.5 |
| Cuscinetto 683ZZ | 1 | perno tilt | 3 × 7 × 3 mm | ISO | standard | 0.3 |
| Squadretta in alluminio per MG90S | 2 | pan e tilt | disco Ø18–20 | denti come il tuo servo | da verificare sul servo | 1.4 |
| Vite a spalla M3 × 8 / spina Ø3 | 3 | perno tilt + 2 perni apertura spalla |  |  | standard | 0.6 |
| Filamento 1.75 mm (spezzoni da 36 mm) | 108 | perni dei cingoli |  |  | standard | 0.0 |
| Servo MG90S | 8 | collo, testa, 2 spalle, 2 aperture, 2 gomiti | 22.8 × 12.2 × 28.5 mm (con albero), alette 32 mm, 13.4 g | 2 fori M2 a ≈ 28 mm (cloni variabili: misurare) | verificato | 18.4 |
| Servo ES9051 | 6 | 2 polsi, 2 rotazioni, 2 pinze | 19.8 × 8.9 × 23.1 mm, 4.3 g, 0.8 kg·cm a 4.8 V | alimentazione max 5.5 V! | verificato | 18.0 |
| Driver servo PCA9685 | 1 | coperchio pancia | 62.5 × 25.4 × 3 mm | 4 fori M2.5 negli angoli | verificato (Adafruit); fori da misurare sul clone | 2.5 |
| ESP32-S3 Zero (Waveshare) | 1 | coperchio pancia | 23.5 × 18 mm (24.8 con USB-C) | bordi castellati, niente fori | verificato | 4.5 |
| XIAO ESP32S3 Sense | 1 | testa | 21 × 17.8 × 15 mm con scheda camera | camera su flat | verificato | 14.0 |
| Display 2.0" ST7789 240×320 | 1 | faccia | 58 × 35 mm, area attiva 40.8 × 30.6 | SPI, connettore PH2.0; 4 fori M2 (da misurare) | verificato | 3.5 |
| IMU MPU6050 (GY-521) | 1 | piastra collo | ≈ 20.5 × 15.5 mm | 2 fori Ø3 | verificato | 1.2 |
| ToF VL53L0X | 2 | frontale e anti-caduta | 13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU) | 2 fori M2 | verificato | 2.6 |
| Ampli I2S MAX98357A | 1 | pancia | 19.4 × 17.8 × 3 mm |  | verificato | 1.5 |
| Altoparlante 28 mm 8 Ω 1 W | 1 | pancia | Ø28 × 5 mm |  | standard | 0.8 |
| Inserti a caldo M2/M2.5/M3 + viti | 60 |  |  |  | standard | 3.0 |
| Cavo siliconico + connettori JST/Dupont | 1 | vedi tabella cablaggio |  |  |  | 4.0 |
| Filamento: PLA crema e corallo, PLA nero, PETG grigio, TPU 95A | 1 | circa 650 g |  |  |  | 12.0 |
| **Totale** | | | | | | **124.0** |

## Da stampare

46 file STL in `out5/`, 179 pezzi, circa 415 g di filamento. `_sx` / `_dx` = lato sinistro / destro.

| File | Q.tà | Materiale | g | Come stamparlo |
|---|---:|---|---:|---|
| `antenna.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_back.stl` | 1 | PLA | 9.1 | PLA crema, faccia esterna sul piatto |
| `belly_badge.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_main.stl` | 1 | PLA | 30.3 | PLA crema, apertura dietro sul piatto, supporti |
| `core.stl` | 1 | PETG | 62.5 | PETG, 4 pareti, 30% gyroid, fondo sul piatto |
| `core_lid.stl` | 2 | PETG | 3.7 | PETG o PLA crema, faccia sopra in basso |
| `core_tray.stl` | 1 | PETG | 4.1 | PETG, piatto |
| `ear.stl` | 2 | PLA | 2.2 | PLA corallo |
| `face_bezel.stl` | 1 | PLA | 1.8 | PLA nero, piatto |
| `finger_a.stl` | 2 | PLA | 1.9 | PETG 100% (ingranaggio) |
| `finger_b.stl` | 2 | PLA | 1.9 | PETG 100% (ingranaggio) |
| `finger_pad_a.stl` | 2 | TPU | 0.2 | TPU |
| `finger_pad_b.stl` | 2 | TPU | 0.2 | TPU |
| `forearm_hb_dx.stl` | 1 | PLA | 3.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hb_sx.stl` | 1 | PLA | 3.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hf_dx.stl` | 1 | PLA | 3.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hf_sx.stl` | 1 | PLA | 3.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_hb_dx.stl` | 1 | PLA | 0.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_hb_sx.stl` | 1 | PLA | 0.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_hf_dx.stl` | 1 | PLA | 0.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_hf_sx.stl` | 1 | PLA | 0.7 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `head_shell_back.stl` | 1 | PLA | 12.8 | PLA crema |
| `head_shell_main.stl` | 1 | PLA | 40.1 | PLA crema, apertura dietro sul piatto, supporti |
| `hubcap.stl` | 8 | PLA | 0.7 | PLA corallo |
| `idler.stl` | 6 | PETG | 8.0 | PETG 50%, di fianco |
| `motor_clamp.stl` | 2 | PETG | 0.6 | PETG 100% |
| `neck_collar.stl` | 1 | PLA | 0.5 | PLA corallo |
| `neck_coupler.stl` | 1 | PETG | 0.5 | PETG 100% |
| `neck_tblock.stl` | 1 | PETG | 1.6 | PETG 100% |
| `pan_deck.stl` | 1 | PETG | 1.6 | PETG |
| `shoulder_bracket_dx.stl` | 1 | PETG | 3.6 | PETG 50% |
| `shoulder_bracket_sx.stl` | 1 | PETG | 3.6 | PETG 50% |
| `shoulder_hood_dx.stl` | 1 | PLA | 4.3 | PLA corallo, supporti |
| `shoulder_hood_sx.stl` | 1 | PLA | 4.3 | PLA corallo, supporti |
| `spacer.stl` | 6 | PETG | 0.1 | PETG 100% |
| `sprocket.stl` | 2 | PETG | 9.2 | PETG 50%, di fianco |
| `tilt_post.stl` | 2 | PLA | 0.2 | PLA |
| `track_link.stl` | 108 | TPU | 0.8 | TPU 95A, 4 pareti, a lotti da 25 |
| `upper_arm_hb_dx.stl` | 1 | PLA | 6.0 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hb_sx.stl` | 1 | PLA | 6.0 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hf_dx.stl` | 1 | PLA | 5.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hf_sx.stl` | 1 | PLA | 5.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hb_dx.stl` | 1 | PLA | 2.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hb_sx.stl` | 1 | PLA | 2.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hf_dx.stl` | 1 | PLA | 2.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hf_sx.stl` | 1 | PLA | 2.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |

## Montaggio

### 1. Telaio e batteria

Inserti a caldo M3 nel telaio. Il pacco 2S2P va saldato a punti con nastro di nichel o comprato già fatto: mai saldare a stagno sulle celle. Isola con carta fish e termorestringente, appoggia sulla schiuma e blocca con la fascetta. Interruttore nella finestra posteriore.

*Viteria:* 4 inserti M3, fascetta, nastro nichel

### 2. Motori

Pressa gli MR105 nelle sedi della parete. Fissa ogni N20 con 2 viti M1.6 nei fori del frontale (interasse 9 mm), poi la staffa a ponte con 2 M2. Il giunto 3→5 mm entra nel cuscinetto: il grano va sul piatto dell'albero a D. Sinistro dietro, destro davanti.

*Viteria:* 4 viti M1.6×4, 4 viti M2×8

### 3. Ripiano schede del telaio

Prima di collegare qualunque cosa regola l'MP1584 della logica a 5.0 V con il multimetro. BMS: B-, BM (punto centrale), B+. Batteria → BMS → interruttore → linee. TB6612 con VM dalla batteria. Il ToF anti-caduta guarda in basso dalla finestra davanti.

*Viteria:* 4 viti M2×6

### 4. Ruote e cingoli

Ogni ruota folle ha 2 cuscinetti 624: vite M4×50 da dentro il telaio, distanziale, ruota, dado autobloccante. Le ruote motrici vanno sul giunto da 5 mm con 2 grani. Unisci 54 maglie per lato con spezzoni di filamento da 36 mm (scalda le punte per ribattere). La ruota folle in basso davanti scorre nell'asola: tirala per tendere il cingolo. Coprimozzi a pressione.

*Viteria:* 6 viti M4×50, 6 dadi, 4 grani M3, 108 perni

### 5. Coperchi del telaio

Coprono davanti e dietro le zone dei motori. Due viti M2 ciascuno.

*Viteria:* 4 viti M2×8

### 6. Pancia

Regola i due MP1584 dei servo a 6.0 V prima di collegarli. Servo spalle con 2 viti M2 nei pilastrini. Servo collo verticale sulla piastra, IMU sopra. I due 6800 entrano dall'alto nella torretta, uno sopra l'altro. Altoparlante con un filo di colla a caldo dietro la griglia. La pancia si avvita sul telaio con 4 M3.

*Viteria:* 8 viti M2×8, 4 viti M3×10

### 7. Coperchio posteriore della pancia

PCA9685 su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sopra su distanziali più alti. Collega l'I2C (SDA, SCL) e il V+ dei servo dalla linea a 6 V. Fai uscire i fasci delle braccia dai passacavi ai lati.

*Viteria:* 4 distanziali M2.5, 4 viti M2.5

### 8. Collo

Centra il servo collo (1500 µs) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e incollato nella flangia. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima con vite M3 trasversale.

*Viteria:* 2 viti M2×6, 1 vite M3×12

### 9. Testa

Display e cornice dal davanti, XIAO dietro il display con la camera nel foro sopra. Servo tilt sui due pilastrini, squadretta sul blocco a T. Dal lato opposto il perno M3 entra nel 683 della torretta. Orecchie e antennina incollate. Chiudi con il coperchio posteriore, 4 viti M2.

*Viteria:* 6 viti M2×8

### 10. Pinze e polsi

Le dita hanno ingranaggi da 14 denti sui perni: monta il servo pinza nella mano, poi le due metà della mano. Il servo di rotazione sta nel blocco polso con l'uscita verso il basso, la mano è avvitata sulla sua squadretta. Centra ogni servo prima di montare le squadrette.

*Viteria:* per lato: 4 viti M2×8, 2 perni Ø2

### 11. Avambracci e braccia

Servo polso nell'avambraccio, forcella del polso sulla sua squadretta. Nel braccio vanno due MG90S: quello del gomito in basso, quello dell'apertura in alto con l'uscita in avanti. Chiudi le due metà con 3 viti M2 per pezzo, lasciando passare il fascio di cavi lungo il lato interno.

*Viteria:* per lato: 8 viti M2×8

### 12. Spalle e montaggio braccia

La staffa si avvita sulla squadretta del servo spalla. Davanti prende la squadretta del servo di apertura, dietro il perno M3 nella boccola. Lascia un'asola di cavo di 40 mm sotto la spallina, poi incolla la spallina sulla staffa.

*Viteria:* per lato: 4 viti M2×8, 1 vite a spalla M3

### 13. Cablaggio e prima accensione

Canali PCA9685: 0–5 braccio sinistro (spalla, apertura, gomito, polso, rotazione, pinza), 6–11 braccio destro, 12 collo, 13 testa. Prima accensione con alimentatore da banco limitato a 1 A, senza servo collegati: controlla 5.0 V e 6.0 V. Poi un servo alla volta. Nel firmware muovi al massimo 3–4 servo insieme: due MP1584 danno circa 3.6 A continui.

