# Bricio v6: distinta, stampa e montaggio

Generato da `out6/report.json` (output di `bricio6_cad.py`). Prezzi indicativi da venditori online economici, dicembre 2026.

## Da comprare

| Componente | Q.tà | Dove | Misure reali | Fori / interfaccia | Verifica | ≈ € |
|---|---:|---|---|---|---|---:|
| Cella 18650 3000 mAh | 4 | pacco 2S2P nel telaio | Ø18.4 × 65.2 mm, 47 g | linguette a nichel saldate a punti | standard | 10.0 |
| BMS/caricatore 2S IP2326 15 W USB-C | 1 | ripiano telaio | ≈ 31 × 20 × 5 mm | piazzole B+ BM B-, uscita | dimensioni variano per venditore: misurare | 2.0 |
| Interruttore a slitta SS-12F15 | 1 | retro telaio | ≈ 10 × 6 × 5 mm | 2 fori M2 a 15 mm | da misurare | 0.2 |
| Modulo MP1584EN | 1 | logica a 5 V (telaio) | 22 × 17 × 4 mm | piazzole IN+ IN- OUT+ OUT-; 3 A max, 1.8 A continui | verificato | 0.6 |
| Regolatore Pololu D36V50F6 (6 V 5.5 A) | 2 | pancia, uno per bus | 25.4 × 25.4 × 9.5 mm, 7 g | 3 fori M2 | verificato (Pololu) | 44.0 |
| Motoriduttore N20 1:150 6 V con encoder | 2 | telaio | riduttore 10 × 12 × 9 mm, lungh. totale max 32.5 mm, albero D Ø3 × 10 | 2 fori M1.6 a 9 mm sul frontale | verificato (disegno Pololu) | 11.0 |
| Driver TB6612FNG | 1 | ripiano telaio | 20.3 × 15.2 mm | passo 2.54 | verificato (Pololu) | 1.5 |
| Giunto rigido 3 → 5 mm | 2 | albero motore → pignone | Ø10 (taglio a Ø5 nel modello) × 15 mm | 2 grani M3 | da scegliere: diametro esterno 5 mm | 1.6 |
| Cuscinetto MR105ZZ | 2 | parete telaio | 5 × 10 × 4 mm | ISO | standard | 0.8 |
| Cuscinetto 624ZZ | 12 | ruote folli | 4 × 13 × 5 mm | ISO | standard | 3.0 |
| Vite M4 × 50 + dado autobloccante | 6 | assi ruote folli |  |  | standard | 1.2 |
| Cuscinetto 6800ZZ | 2 | collo | 10 × 19 × 5 mm | ISO | standard | 1.0 |
| Tubo alluminio 10 × 8 mm | 1 | collo, 55 mm | Ø10 / Ø8 |  | standard | 1.5 |
| Cuscinetto 683ZZ | 1 | perno tilt | 3 × 7 × 3 mm | ISO | standard | 0.3 |
| Squadretta in alluminio per STS3032 | 2 | pan e tilt | disco Ø18–20 | denti come lo scanalato dell'STS3032 | da verificare sul servo | 3.0 |
| Vite a spalla M3 × 8 / spina Ø3 | 2 | perni apertura spalla |  |  | standard | 0.4 |
| Vite M3 × 14 + inserto a caldo M3 | 1 | perno tilt (6 mm nel blocco a T) |  | gira nel 683ZZ | standard | 0.1 |
| Grano M3 × 4 | 2 | tubo collo: flangia e blocco a T |  |  | standard | 0.1 |
| Vite M2 × 6 + rondella M2 larga | 4 | perni interni gomito e polso | rondella Ø8 | vite nel perno stampato Ø5 (la forcella gira sul perno) | standard | 0.2 |
| Vite M2 × 35 + dado M2 | 4 | mano: perno dito B + chiusura coperchio | dado incassato |  | standard | 0.4 |
| Vite M2 × 25 + dado M2 | 2 | chiusura delle due metà del braccio | testa e dado incassati |  | standard | 0.2 |
| Filamento 1.75 mm (spezzoni da 36 mm) | 116 | perni dei cingoli |  |  | standard | 0.0 |
| Servo seriale Feetech STS3032 | 8 | collo, testa, 2 spalle, 2 aperture, 2 gomiti | 23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V | bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello | misure da distributore: verificare alette e fori | 120.0 |
| Servo seriale Feetech SCS0009 | 6 | 2 polsi, 2 rotazioni, 2 pinze | 23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo | fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione | verificato (STEP ufficiale SC09) | 54.0 |
| Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori) | 1 | coperchio pancia | 40 × 20 mm | 2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus A STS, bus B SCS | schema Feetech/Waveshare | 2.0 |
| ESP32-S3 Zero (Waveshare) | 1 | coperchio pancia | 23.5 × 18 mm (24.8 con USB-C) | bordi castellati, niente fori | verificato | 4.5 |
| XIAO ESP32S3 Sense | 1 | testa | 21 × 17.8 × 15 mm con scheda camera | camera su flat | verificato | 14.0 |
| Display 2.0" ST7789 240×320 | 1 | faccia | 58 × 35 mm, area attiva 40.8 × 30.6 | SPI, connettore PH2.0; 4 fori M2 (da misurare) | verificato | 3.5 |
| IMU MPU6050 (GY-521) | 1 | piastra collo | ≈ 20.5 × 15.5 mm | 2 fori Ø3 | verificato | 1.2 |
| Sensore di flusso ottico PAA5100JE (Pimoroni, versione near) | 1 | sotto il telaio, davanti alle batterie | 24 × 24.5 × 5 mm | SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine | verificato (Pimoroni); posizione della lente da controllare sul pezzo | 20.0 |
| ToF VL53L0X | 2 | frontale e anti-caduta | 13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU) | 2 fori M2 | verificato | 2.6 |
| Ampli I2S MAX98357A | 1 | pancia | 19.4 × 17.8 × 3 mm |  | verificato | 1.5 |
| Altoparlante 28 mm 8 Ω 1 W | 1 | pancia | Ø28 × 5 mm |  | standard | 0.8 |
| Inserti a caldo M2/M2.5/M3 + viti | 60 |  |  |  | standard | 3.0 |
| Cavo siliconico + connettori JST/Dupont | 1 | vedi tabella cablaggio |  |  |  | 4.0 |
| Filamento: PLA crema e corallo, PLA nero, PETG grigio, TPU 95A | 1 | circa 650 g |  |  |  | 12.0 |
| **Totale** | | | | | | **326.0** |

## Da stampare

46 file STL in `out6/`, 189 pezzi, circa 438 g di filamento. `_sx` / `_dx` = lato sinistro / destro.

| File | Q.tà | Materiale | g | Come stamparlo |
|---|---:|---|---:|---|
| `antenna.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_back.stl` | 1 | PLA | 9.1 | PLA crema, faccia esterna sul piatto |
| `belly_badge.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_main.stl` | 1 | PLA | 30.2 | PLA crema, apertura dietro sul piatto, supporti |
| `core.stl` | 1 | PETG | 67.7 | PETG, 4 pareti, 30% gyroid, fondo sul piatto |
| `core_lid.stl` | 2 | PETG | 4.5 | PETG o PLA crema, faccia sopra in basso |
| `core_tray.stl` | 1 | PETG | 4.1 | PETG, piatto |
| `ear.stl` | 2 | PLA | 2.2 | PLA corallo |
| `face_bezel.stl` | 1 | PLA | 1.8 | PLA nero, piatto |
| `finger_a.stl` | 2 | PETG | 1.5 | PETG 100%, di piatto (ingranaggio a settore) |
| `finger_b.stl` | 2 | PETG | 1.6 | PETG 100%, di piatto (ingranaggio a settore) |
| `finger_pad_a.stl` | 2 | TPU | 0.2 | TPU |
| `finger_pad_b.stl` | 2 | TPU | 0.2 | TPU |
| `forearm_hb_dx.stl` | 1 | PLA | 4.3 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hb_sx.stl` | 1 | PLA | 4.3 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hf_dx.stl` | 1 | PLA | 4.3 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `forearm_hf_sx.stl` | 1 | PLA | 4.3 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_body_dx.stl` | 1 | PLA | 5.1 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_body_sx.stl` | 1 | PLA | 5.1 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_cover_dx.stl` | 1 | PLA | 1.3 | PLA, faccia esterna sul piatto |
| `hand_cover_sx.stl` | 1 | PLA | 1.3 | PLA, faccia esterna sul piatto |
| `hand_spacer_dx.stl` | 2 | PLA | 0.4 | PLA 100%, in piedi |
| `hand_spacer_sx.stl` | 2 | PLA | 0.4 | PLA 100%, in piedi |
| `head_shell_back.stl` | 1 | PLA | 12.8 | PLA crema |
| `head_shell_main.stl` | 1 | PLA | 40.1 | PLA crema, apertura dietro sul piatto, supporti |
| `hubcap.stl` | 8 | PLA | 0.7 | PLA corallo |
| `idler.stl` | 6 | PETG | 8.0 | PETG 50%, di fianco |
| `motor_clamp.stl` | 2 | PETG | 0.6 | PETG 100% |
| `neck_collar.stl` | 1 | PLA | 0.5 | PLA corallo |
| `neck_coupler.stl` | 1 | PETG | 0.5 | PETG 100% |
| `neck_tblock.stl` | 1 | PETG | 1.6 | PETG 100% |
| `pan_deck.stl` | 1 | PETG | 1.6 | PETG |
| `shoulder_bracket_dx.stl` | 1 | PETG | 3.9 | PETG 50% |
| `shoulder_bracket_sx.stl` | 1 | PETG | 3.9 | PETG 50% |
| `spacer.stl` | 6 | PETG | 0.1 | PETG 100% |
| `sprocket.stl` | 2 | PETG | 9.2 | PETG 50%, di fianco |
| `tilt_post.stl` | 2 | PLA | 0.2 | PLA |
| `track_link.stl` | 116 | TPU | 0.8 | TPU 95A, 4 pareti, a lotti da 25 |
| `upper_arm_hb_dx.stl` | 1 | PLA | 5.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hb_sx.stl` | 1 | PLA | 5.8 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hf_dx.stl` | 1 | PLA | 6.4 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `upper_arm_hf_sx.stl` | 1 | PLA | 6.4 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hb_dx.stl` | 1 | PLA | 3.9 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hb_sx.stl` | 1 | PLA | 3.9 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hf_dx.stl` | 1 | PLA | 4.0 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `wrist_block_hf_sx.stl` | 1 | PLA | 4.0 | PLA, piano di taglio sul piatto, 4 pareti 25% |

## Montaggio

### 1. Telaio e batteria

Inserti a caldo M3 nel telaio. Il pacco 2S2P va saldato a punti con nastro di nichel o comprato già fatto: mai saldare a stagno sulle celle. Isola con carta fish e termorestringente, appoggia sulla schiuma e blocca con la fascetta. Interruttore nella finestra posteriore.

*Viteria:* 4 inserti M3, fascetta, nastro nichel

### 2. Motori

Pressa gli MR105 nelle sedi della parete. Fissa ogni N20 con 2 viti M1.6 nei fori del frontale (interasse 9 mm), poi la staffa a ponte con 2 M2. Il giunto 3→5 mm entra nel cuscinetto: il grano va sul piatto dell'albero a D. Sinistro dietro, destro davanti.

*Viteria:* 4 viti M1.6×4, 4 viti M2×8

### 3. Ripiano schede del telaio

Prima di collegare qualunque cosa regola l'MP1584 della logica a 5.0 V con il multimetro. BMS: B-, BM (punto centrale), B+. Batteria → BMS → interruttore → linee. TB6612 con VM dalla batteria. Il ToF anti-caduta guarda in basso dalla finestra davanti a destra; il sensore di flusso ottico si avvita a faccia in giù sulle due colonnine davanti alle batterie, con la lente sopra la finestra del fondo (se la lente non è centrata, sposta la finestra prima di stampare). Il firmware confronta il suo spostamento con gli encoder: se i cingoli girano e il pavimento non si muove, il robot sta slittando o è incastrato.

*Viteria:* 4 viti M2×6

### 4. Ruote e cingoli

Ogni ruota folle ha 2 cuscinetti 624: vite M4×50 da dentro il telaio, distanziale, ruota, dado autobloccante. Le ruote motrici vanno sul giunto da 5 mm con 2 grani. Unisci 58 maglie per lato con spezzoni di filamento da 36 mm (scalda le punte per ribattere). La ruota folle in basso davanti scorre nell'asola: tirala per tendere il cingolo. Coprimozzi a pressione.

*Viteria:* 6 viti M4×50, 6 dadi, 4 grani M3, 116 perni

### 5. Coperchi del telaio

Coprono davanti e dietro le zone dei motori. Due viti M2 ciascuno.

*Viteria:* 4 viti M2×8

### 6. Pancia

I due regolatori Pololu da 6 V vanno sulle pareti laterali con 3 viti M2: A alimenta il bus STS3032, B il bus SCS0009. Servo spalle con 2 viti M2 nei pilastrini. Servo collo verticale sulla piastra, IMU sopra. I due 6800 entrano dall'alto nella torretta, uno sopra l'altro. Altoparlante con un filo di colla a caldo dietro la griglia. La pancia si avvita sul telaio con 4 M3.

*Viteria:* 8 viti M2×8, 4 viti M3×10

### 7. Coperchio posteriore della pancia

Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sopra su distanziali più alti. Due canali half-duplex: UART1 → bus A (STS3032), UART2 → bus B (SCS0009); ogni bus prende il suo 6 V. Fai uscire i fasci delle braccia dai passacavi ai lati: per braccio bastano 6 fili (2 bus × V+ GND DATA).

*Viteria:* 4 distanziali M2.5, 4 viti M2.5

### 8. Collo

Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.

*Viteria:* 2 viti M2×6, 2 grani M3×4, 1 inserto M3

### 9. Testa

Display e cornice dal davanti, XIAO dietro il display con la camera nel foro sopra. Servo tilt sui due pilastrini, squadretta sul blocco a T con 2 viti M2 nella parte piena in alto. Dal lato opposto la vite M3×14 passa nel 683 della torretta e si avvita per 6 mm nell'inserto del blocco a T. Orecchie e antennina incollate. Chiudi con il coperchio posteriore, 4 viti M2.

*Viteria:* 6 viti M2×8

### 10. Pinze e polsi

Pinza: il servo pinza entra nel corpo mano dal lato aperto e si avvita con 2 viti M2 sulle due linguette (alto e barra sotto). Centra il servo, chiudi le dita, poi infila il dito A sull'albero: la squadretta a un braccio sta incassata nel dito, fissala con la vite centrale. Il dito B gira sulla vite M2×35 con il distanziale; i settori dentati devono ingranare con le dita chiuse. Chiudi il coperchio interno (il perno corto entra nel foro del dito A) con le due viti M2×35 (dadi incassati). Il servo di rotazione entra nel blocco polso con l'uscita in basso, 2 viti M2 sulle linguette (sono sulla giunzione: tengono anche le due metà). La mano si avvita alla squadretta di rotazione con 2 viti M2 + la vite centrale. Il cavo del bus esce di lato dalla mano e rientra nel polso: lascia un'asola che permetta ±90°.

*Viteria:* per lato: 2 viti M2×35 + dadi, 6 viti M2×6, squadrette dei servo

### 11. Avambracci e braccia

Ogni servo nel braccio si avvita con 2 viti M2 sulle sue linguette. Quelle del gomito e del polso stanno sulla giunzione tra le due metà, quindi le chiudono. Avambraccio: servo polso, poi la forcella del polso: la gamba esterna si avvita sulla squadretta (2 viti M2), la gamba interna gira sul perno stampato Ø5 ed è trattenuta da vite M2×6 e rondella larga. Braccio: STS3032 del gomito in basso, STS3032 dell'apertura in alto con l'uscita in avanti, chiudi le metà con la vite M2×25 (testa e dado incassati). La forcella del gomito si monta come quella del polso. Centra i servo prima di avvitare le squadrette. I servo sono collegati in catena: il cavo a 3 fili passa da un servo al successivo lungo il lato interno.

*Viteria:* per lato: 8 viti M2×6, 4 viti M2 per le squadrette, 2 viti M2×6 + rondelle, 1 vite M2×25 + dado

### 12. Spalle e montaggio braccia

Centra il servo spalla, monta la sua squadretta e avvita la staffa sulla squadretta con 2 viti M2 (il foro centrale serve per la vite della squadretta). Davanti prende la squadretta del servo di apertura, dietro il perno M3 nella boccola. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.

*Viteria:* per lato: 4 viti M2×8, 1 vite a spalla M3

### 13. Cablaggio e prima accensione

Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus A (STS3032): 1 collo, 2 testa, 3–5 braccio sinistro (spalla, apertura, gomito), 6–8 destro. Bus B (SCS0009): 11–13 sinistro (polso, rotazione, pinza), 14–16 destro. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, limita la coppia per giunto e toglie la coppia per insegnare i movimenti a mano.

