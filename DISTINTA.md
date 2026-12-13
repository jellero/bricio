# Bricio v7: distinta, stampa e montaggio

Generato da `out7/report.json` (output di `bricio7_cad.py`). Prezzi indicativi da venditori online economici, dicembre 2026.

## Da comprare

| Componente | Q.tà | Dove | Misure reali | Fori / interfaccia | Verifica | ≈ € |
|---|---:|---|---|---|---|---:|
| Cella 18650 3000 mAh | 4 | pacco 2S2P nel telaio | Ø18.4 × 65.2 mm, 47 g | linguette a nichel saldate a punti | standard | 10.0 |
| BMS/caricatore 2S IP2326 15 W USB-C | 1 | ripiano telaio | ≈ 31 × 20 × 5 mm | piazzole B+ BM B-, uscita | dimensioni variano per venditore: misurare | 2.0 |
| Interruttore a slitta SS-12F15 | 1 | retro telaio | ≈ 10 × 6 × 5 mm | 2 fori M2 a 15 mm | da misurare | 0.2 |
| Modulo MP1584EN | 1 | logica a 5 V (telaio) | 22 × 17 × 4 mm | piazzole IN+ IN- OUT+ OUT-; 3 A max, 1.8 A continui | verificato | 0.6 |
| Regolatore Pololu D36V50F6 (6 V 5.5 A) | 2 | fondo della pancia, uno per lato | 25.4 × 25.4 × 9.5 mm, 7 g | 3 fori M2 | verificato (Pololu) | 44.0 |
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
| Squadretta folle posteriore per STS3215 | 8 | lato opposto all'uscita di ogni STS3215 | disco Ø20, 4 fori a 7 mm dal centro | si avvita sul perno posteriore del servo | inclusa in alcune confezioni: controlla prima di ordinarla | 12.0 |
| Tondino acciaio Ø3 mm, tagliato a 27 mm e 18 mm | 4 | alberi delle dita: 2 per pinza (A 27 mm, B 18 mm) |  |  | standard | 1.2 |
| Vite M1.6 × 10 + dado autobloccante | 12 | perni delle falangi in punta: 6 per pinza |  |  | standard | 0.6 |
| Inserti a caldo in ottone M2.5 × 4 | 6 | pareti delle spalle: 3 per parete, dove si avvitano alla piastra base | Ø esterno 3.5 |  | standard | 0.6 |
| Epossidica bicomponente 5 minuti | 1 | blocca i 6800ZZ nella loro sede stampata |  |  | standard | 4.0 |
| Vite M3 × 14 + inserto a caldo M3 | 1 | perno tilt (6 mm nel blocco a T) |  | gira nel 683ZZ | standard | 0.1 |
| Grano M3 × 4 | 2 | tubo collo: flangia e blocco a T |  |  | standard | 0.1 |
| Filamento 1.75 mm (spezzoni da 36 mm) | 138 | perni dei cingoli |  |  | standard | 0.0 |
| Servo seriale Feetech STS3215 (versione 7.4 V) | 8 | 2 spalle, 2 aperture, 2 gomiti, 2 polsi | 45.2 × 24.7 × 35 mm, 55 g; 16.5 kg·cm stallo a 6 V (19.5 a 7.4 V), ≈6.5 continui | doppia squadretta (uscita + folle), fori M2 sulle due facce; bus TTL, ritorno posizione (12 bit), carico, velocità, tensione, temperatura | verificato (STEP ufficiale del braccio SO-ARM100) | 128.0 |
| Servo seriale Feetech STS3032 | 4 | collo, testa, 2 pinze | 23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V | bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello | misure da distributore: verificare alette e fori | 60.0 |
| Servo seriale Feetech SCS0009 | 2 | 2 rotazioni del polso | 23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo | fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione | verificato (STEP ufficiale SC09) | 18.0 |
| Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori) | 1 | coperchio pancia | 40 × 20 mm | 2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus ST (STS3215 + STS3032), bus SC (SCS0009) | schema Feetech/Waveshare | 2.0 |
| ESP32-S3 Zero (Waveshare) | 1 | coperchio pancia | 23.5 × 18 mm (24.8 con USB-C) | bordi castellati da saldare | verificato | 4.5 |
| XIAO ESP32S3 Sense | 1 | testa | 21 × 17.8 × 15 mm con scheda camera | camera su flat | verificato | 14.0 |
| Display 2.4" ILI9341 240×320 (Waveshare) | 1 | faccia, dietro la visiera | 70.5 × 43.3 mm, area attiva 48.96 × 36.72 | SPI 4 fili; posizione dell'area attiva sul modulo da controllare | misure Waveshare | 12.0 |
| IMU MPU6050 (GY-521) | 1 | piastra base dello scheletro | ≈ 20.5 × 15.5 mm | 2 fori Ø3 | verificato | 1.2 |
| Sensore di flusso ottico PAA5100JE (Pimoroni, versione near) | 1 | sotto il telaio, davanti alle batterie | 24 × 24.5 × 5 mm | SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine | verificato (Pimoroni); posizione della lente da controllare sul pezzo | 20.0 |
| ToF VL53L0X | 2 | frontale e anti-caduta | 13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU) | 2 fori M2 | verificato | 2.6 |
| Ampli I2S MAX98357A | 1 | pancia | 19.4 × 17.8 × 3 mm |  | verificato | 1.5 |
| Altoparlante 28 mm 8 Ω 1 W | 1 | pancia | Ø28 × 5 mm |  | standard | 0.8 |
| Inserti a caldo M2/M2.5/M3 + viti (M2 × 6 per gli STS3215, M2.5 × 6 per le squadrette) | 110 |  |  |  | standard | 5.5 |
| Cavo siliconico + connettori JST/Dupont | 1 | vedi tabella cablaggio |  |  |  | 4.0 |
| Filamento: PLA azzurro pastello e corallo, PETG crema e grigio, TPU 95A | 1 | circa 750 g |  |  |  | 14.0 |
| **Totale** | | | | | | **388.0** |

## Da stampare e da fresare

52 file in `out7/`, 226 pezzi, circa 582 g di filamento. Al CNC: le 2 staffe delle spalle in alluminio 2 mm (sagoma piana in `shoulder_bracket_piano.dxf`, da specchiare per il lato destro) e la visiera in acrilico fumé 2 mm. `_sx` / `_dx` = lato sinistro / destro.

| File | Q.tà | Materiale | g | Come stamparlo |
|---|---:|---|---:|---|
| `belly_back.stl` | 1 | PLA | 13.2 | PLA azzurro pastello, faccia esterna sul piatto |
| `belly_badge.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_main.stl` | 1 | PLA | 29.5 | PLA azzurro pastello, apertura dietro sul piatto, supporti |
| `core.stl` | 1 | PETG | 82.9 | PETG, 4 pareti, 30% gyroid, fondo sul piatto |
| `core_lid.stl` | 2 | PETG | 6.4 | PETG o PLA azzurro pastello, faccia sopra in basso |
| `core_tray.stl` | 1 | PETG | 4.1 | PETG, piatto |
| `ear.stl` | 2 | PLA | 2.2 | PLA corallo |
| `finger_a0.stl` | 2 | PETG | 2.4 |  |
| `finger_a1.stl` | 2 | PETG | 2.4 |  |
| `finger_b0.stl` | 2 | PETG | 2.0 |  |
| `finger_pad_a0d.stl` | 2 | TPU | 0.2 |  |
| `finger_pad_a0p.stl` | 2 | TPU | 0.2 |  |
| `finger_pad_a1d.stl` | 2 | TPU | 0.2 |  |
| `finger_pad_a1p.stl` | 2 | TPU | 0.2 |  |
| `finger_pad_b0d.stl` | 2 | TPU | 0.2 |  |
| `finger_pad_b0p.stl` | 2 | TPU | 0.2 |  |
| `finger_tip_a0.stl` | 2 | PETG | 1.3 |  |
| `finger_tip_a1.stl` | 2 | PETG | 1.3 |  |
| `finger_tip_b0.stl` | 2 | PETG | 1.3 |  |
| `forearm_hb_dx.stl` | 1 | PETG | 5.6 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hb_sx.stl` | 1 | PETG | 5.6 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hf_dx.stl` | 1 | PETG | 5.6 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hf_sx.stl` | 1 | PETG | 5.6 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `grip_gear_a.stl` | 2 | PETG | 0.7 | PETG 100%, modulo 1, due settori da 24 denti sullo stesso mozzo |
| `grip_gear_b.stl` | 2 | PETG | 0.4 | PETG 100%, modulo 1, settore da 24 denti (nella fessura del mozzo del dito B) |
| `grip_gear_s.stl` | 2 | PETG | 0.3 | PETG 100%, modulo 1, 12 denti |
| `hand_dx.stl` | 1 | PETG | 6.7 | PETG, bordo inferiore sul piatto, 5 perimetri 40% |
| `hand_sx.stl` | 1 | PETG | 6.8 | PETG, bordo inferiore sul piatto, 5 perimetri 40% |
| `head_frame.stl` | 1 | PETG | 14.1 | PETG 100%, piastra frontale sul piatto |
| `head_shell_back.stl` | 1 | PLA | 15.4 | PLA azzurro pastello |
| `head_shell_main.stl` | 1 | PLA | 41.0 | PLA azzurro pastello, apertura dietro sul piatto, supporti |
| `hubcap.stl` | 8 | PLA | 0.7 | PLA corallo |
| `idler.stl` | 6 | PETG | 8.0 | PETG 50%, di fianco |
| `motor_clamp.stl` | 2 | PETG | 0.6 | PETG 100% |
| `neck_bridge.stl` | 1 | PETG | 4.9 | PETG, ponte sul piatto e sede dei cuscinetti in alto, supporti sotto la piastrina del servo, 5 perimetri |
| `neck_collar.stl` | 1 | PLA | 1.8 | PLA corallo |
| `neck_coupler.stl` | 1 | PETG | 0.5 | PETG 100% |
| `neck_tblock.stl` | 1 | PETG | 1.6 | PETG 100% |
| `shoulder_bracket_dx.stl` | 1 | PETG | 20.1 | PETG, piastra sul piatto, 5 perimetri, 40% gyroid |
| `shoulder_bracket_sx.stl` | 1 | PETG | 20.1 | PETG, piastra sul piatto, 5 perimetri, 40% gyroid |
| `shoulder_plate.stl` | 2 | PETG | 3.9 | PETG, di fianco con la faccia liscia sul piatto, 5 perimetri, 40% gyroid |
| `spacer.stl` | 6 | PETG | 0.1 | PETG 100% |
| `sprocket.stl` | 2 | PETG | 9.2 | PETG 50%, di fianco |
| `torso_plate.stl` | 1 | PETG | 19.6 | PETG, di piatto, supporti sotto la tazza dell'altoparlante, 5 perimetri, 40% gyroid |
| `track_link.stl` | 138 | TPU | 0.8 | TPU 95A, 4 pareti, a lotti da 25 |
| `upper_arm_hb_dx.stl` | 1 | PETG | 5.8 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hb_sx.stl` | 1 | PETG | 5.8 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hf_dx.stl` | 1 | PETG | 5.8 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hf_sx.stl` | 1 | PETG | 5.8 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `visor_acrylic.stl` | 1 | PETG | 4.4 |  |
| `wrist_block_dx.stl` | 1 | PETG | 6.7 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `wrist_block_sx.stl` | 1 | PETG | 6.7 | PETG, piano di taglio sul piatto, 4 pareti 40% |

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

Ogni ruota folle ha 2 cuscinetti 624: vite M4×50 da dentro il telaio, distanziale, ruota, dado autobloccante. Le ruote motrici vanno sul giunto da 5 mm con 2 grani. Unisci 69 maglie per lato con spezzoni di filamento da 36 mm (scalda le punte per ribattere). La ruota folle in basso davanti scorre nell'asola: tirala per tendere il cingolo. Coprimozzi a pressione.

*Viteria:* 6 viti M4×50, 6 dadi, 4 grani M3, 138 perni

### 5. Coperchi del telaio

Coprono davanti e dietro le zone dei motori. Due viti M2 ciascuno.

*Viteria:* 4 viti M2×8

### 6. Scheletro del busto

Lo scheletro porta tutto e il guscio della pancia è solo una copertura. Quattro pezzi stampati in PETG, con fori triangolari a reticolo: piastra base, due pareti, ponte del collo. 1) Inserti: scalda e affonda i 3 inserti in ottone M2.5 nel fondo di ogni parete. 2) Ogni servo spalla si avvita sulla sua parete con 4 viti M2×10 dall'interno. 3) Le due pareti si avvitano alla piastra base da sotto, 3 viti M2.5×10 per parete negli inserti. 4) Servo collo avvitato da sotto alla piastrina del ponte (2 viti M2); squadretta e giunto si montano dall'alto attraverso la sede; poi i due 6800ZZ con una goccia di epossidica sul diametro esterno. 5) Il ponte scende dall'alto nelle guide delle pareti e si avvita sopra di esse, 2 viti M2 per lato. 6) Piastra base sul telaio, 4 viti M3 negli inserti del telaio. Sulla piastra: i due regolatori, l'IMU e l'ampli sulle torrette (viti M2.5 autofilettanti); l'altoparlante entra a scatto nella tazza davanti (per toglierlo si allargano i 3 dentini con un cacciavite piccolo); il ToF frontale si avvita sulla linguetta sopra.

*Viteria:* 6 inserti M2.5, 4 viti M3×8, 6 viti M2.5×10, 12 viti M2.5×6 autofilettanti, 8 viti M2×10, 6 viti M2×6, epossidica

### 7. Guscio della pancia

Il guscio è una copertura: si infila dall'alto sopra lo scheletro, le squadrette delle spalle passano dai fori laterali e la sede del collo esce dal foro in alto. Il collare corallo lo blocca con 2 viti M2 nella flangia della sede del collo. Per aprirlo bastano queste 2 viti (più le 4 del coperchio posteriore).

*Viteria:* 2 viti M2×8

### 8. Coperchio posteriore della pancia

Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sotto. Due canali half-duplex: UART1 → bus ST (STS3215 e STS3032), UART2 → bus SC (SCS0009). Ogni regolatore alimenta il suo lato. Per braccio bastano 4 fili: V+, GND, DATA-ST, DATA-SC.

*Viteria:* 4 distanziali M2.5, 4 viti M2.5

### 9. Collo

Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.

*Viteria:* 2 viti M2×6, 2 grani M3×4, 1 inserto M3

### 10. Testa

Prima lo scheletro, che porta tutto: servo tilt avvitato con 2 viti M2 sulla guancia destra, 683ZZ nella sede della guancia sinistra. Display su 4 distanziali della piastra frontale (4 viti M2), XIAO sul ripiano con il microfono verso l'alto, camera nella tasca sopra il display. Monta lo scheletro sul collo: squadretta sul blocco a T con 2 viti M2, dal lato opposto la vite M3×14 passa nel 683 e si avvita nell'inserto del blocco a T. Il guscio è una copertura: si infila dal davanti, il display arriva a filo della finestra e 2 viti M2 da sotto lo fissano ai piedini dello scheletro. Visiera di acrilico fumé con biadesivo trasparente sul piano della faccia. Orecchie e antennina incollate, coperchio posteriore con 4 viti M2

*Viteria:* 6 viti M2×8, biadesivo trasparente

### 11. Pinze e polsi

Pinza a tre dita su una lama, con i due servo affiancati. Avvita la squadretta del servo di rotazione (SCS0009) sotto il ponte del polso con 2 viti M2: il servo sta capovolto e il suo corpo gira insieme alla mano. Le alette del servo di rotazione si avvitano sulle due colonnine della lama (2 viti M2). Lo STS3032 sta coricato accanto: infila il corpo nella finestra della guancia e avvita le due alette sulla guancia (2 viti M2). Sull'uscita va il pignone da 12 denti (vite centrale del servo): sta al centro della mano, appena sopra la lama. Infila i due alberi (tondino M3): l'albero A passa nel primo dito, nel primo supporto, nel settore dentato, nel secondo supporto e nel secondo dito; l'albero B passa nel primo supporto a forcella, nel dito singolo con il suo settore dentato infilato nella fessura del mozzo, e nel secondo supporto. Fissa dita e settori agli alberi con una goccia di cianoacrilato, con il servo centrato (posizione 2048) e le dita aperte. Il settore A ingrana con il pignone sopra e con il settore B di lato: i due lati chiudono insieme e tutti gli ingranaggi stanno al centro, tra le dita. Le falangi in punta si montano sulle forcelle con un perno M1.6 (vite + dado autobloccante). La biella che piega la punta insieme alla prima falange arriva nella prossima versione. Incolla i cuscinetti di TPU sulle facce interne. Il cavo del bus scende dietro il ponte del polso con un'asola che permette ±90° di rotazione.

*Viteria:* per lato: 6 viti M2×6, tondino M3 da 27 mm (albero A) e 18 mm (albero B), 6 viti M1.6×10 + dadi, cianoacrilato

### 12. Avambracci e braccia

Gli STS3215 hanno due squadrette: quella con l'uscita e quella folle dietro. Ogni forcella si avvita su tutte e due con 4 viti M2.5: giunto rigido e senza gioco. Centra ogni servo (posizione 2048) prima di avvitare le forcelle. Avambraccio: le due metà si chiudono attorno alla parte alta del servo polso con 4 viti M2 nelle sue facce. Braccio: le due metà si chiudono attorno al servo gomito nello stesso modo; le gambe in alto vanno sulle squadrette del servo di apertura. I cavi passano in catena da un servo al successivo lungo il lato interno.

*Viteria:* per lato: 8 viti M2×6, 24 viti M2.5×6

### 13. Spalle e montaggio braccia

Staffa stampata in PETG. Avvita il servo di apertura tra le guance (4 viti M2 per guancia, il connettore esce dalla finestra dietro), poi la piastra della staffa sulla squadretta del servo spalla con 4 viti M2.5. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.

*Viteria:* per lato: 4 viti M2×6, 4 viti M2×10, 4 viti M2.5×12

### 14. Cablaggio e prima accensione

Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus ST: 1 collo, 2 testa, 3–6 braccio sinistro (spalla, apertura, gomito, polso), 7–10 destro, 11 pinza sinistra, 12 pinza destra. Bus SC: 21 rotazione sinistra, 22 rotazione destra. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, stima il peso dell'oggetto in mano dal carico di spalla e gomito e, se è pesante, lo porta vicino al corpo prima di muoversi; se un servo scalda, appoggia il braccio.

