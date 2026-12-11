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
| Molla a trazione Ø5, filo 0.8 mm inox, ≈0.5 N/mm | 2 | compensazione del peso del braccio (dentro la pancia) | corpo ≈16 mm + ganci | precarico ≈15 N; filo Dyneema Ø1 dal gancio al perno | da scegliere su catalogo molle | 1.0 |
| Vite a spalla M2.5 × 4 (perno della molla) | 2 | squadretta folle del servo spalla, a 7 mm dal centro |  |  | standard | 0.4 |
| Lamiera di alluminio 5052 spessore 2 mm | 1 | scheletro: piastra base, 2 pareti spalle, 2 staffe spalla (CNC, pieghe a 90°) | lastra 300 × 300 mm |  | standard | 18.0 |
| Blocchetto di alluminio 6061 30 × 30 × 15 mm | 1 | sede dei cuscinetti del collo, fresata al CNC |  |  | standard | 3.0 |
| Distanziali in nylon M2.5 × 4 mm | 12 | schede sulla piastra in alluminio |  | isolano le schede dall'alluminio | standard | 1.2 |
| Acrilico fumé 2 mm | 1 | visiera, tagliata al CNC | 72 × 52 mm, raggio 14 | biadesivo trasparente sul piano della faccia | standard | 2.0 |
| Vite M3 × 14 + inserto a caldo M3 | 1 | perno tilt (6 mm nel blocco a T) |  | gira nel 683ZZ | standard | 0.1 |
| Grano M3 × 4 | 2 | tubo collo: flangia e blocco a T |  |  | standard | 0.1 |
| Vite M2 × 35 + dado M2 | 4 | mano: perno dito B + chiusura coperchio | dado incassato |  | standard | 0.4 |
| Filamento 1.75 mm (spezzoni da 36 mm) | 138 | perni dei cingoli |  |  | standard | 0.0 |
| Servo seriale Feetech STS3215 (versione 7.4 V) | 8 | 2 spalle, 2 aperture, 2 gomiti, 2 polsi | 45.2 × 24.7 × 35 mm, 55 g; 16.5 kg·cm stallo a 6 V (19.5 a 7.4 V), ≈6.5 continui | doppia squadretta (uscita + folle), fori M2 sulle due facce; bus TTL, ritorno posizione (12 bit), carico, velocità, tensione, temperatura | verificato (STEP ufficiale del braccio SO-ARM100) | 128.0 |
| Servo seriale Feetech STS3032 | 4 | collo, testa, 2 pinze | 23.2 × 12.1 × 28.5 mm, ≈20 g, 4.5 kg·cm stallo / 1.5 continui a 6 V | bus TTL half-duplex; ritorno posizione (12 bit), carico, velocità, tensione, temperatura. Alette e fori come MG90S nel modello | misure da distributore: verificare alette e fori | 60.0 |
| Servo seriale Feetech SCS0009 | 2 | 2 rotazioni del polso | 23.25 × 12.1 × 25.2 mm (28.3 con albero), flangia 32.5 mm, ≈13 g, 2.3 kg·cm stallo | fori flangia a 28.4 mm; 4–6 V; ritorno posizione (10 bit), carico, tensione | verificato (STEP ufficiale SC09) | 18.0 |
| Interfaccia bus a 2 canali (74HC126 + 74HC04 su millefori) | 1 | coperchio pancia | 40 × 20 mm | 2 linee DATA half-duplex dall'ESP32 (UART1, UART2): bus ST (STS3215 + STS3032), bus SC (SCS0009) | schema Feetech/Waveshare | 2.0 |
| ESP32-S3 Zero (Waveshare) | 1 | coperchio pancia | 23.5 × 18 mm (24.8 con USB-C) | bordi castellati, niente fori | verificato | 4.5 |
| XIAO ESP32S3 Sense | 1 | testa | 21 × 17.8 × 15 mm con scheda camera | camera su flat | verificato | 14.0 |
| Display 2.4" ILI9341 240×320 (Waveshare) | 1 | faccia, dietro la visiera | 70.5 × 43.3 mm, area attiva 48.96 × 36.72 | SPI 4 fili; posizione dell'area attiva sul modulo da controllare | misure Waveshare | 12.0 |
| IMU MPU6050 (GY-521) | 1 | piastra base dello scheletro | ≈ 20.5 × 15.5 mm | 2 fori Ø3 | verificato | 1.2 |
| Sensore di flusso ottico PAA5100JE (Pimoroni, versione near) | 1 | sotto il telaio, davanti alle batterie | 24 × 24.5 × 5 mm | SPI; campo 15–35 mm dal pavimento (montato a ≈21 mm); 2 viti M2 sulle colonnine | verificato (Pimoroni); posizione della lente da controllare sul pezzo | 20.0 |
| ToF VL53L0X | 2 | frontale e anti-caduta | 13 × 18 mm (formato Pololu) o 25 × 10.7 (CJMCU) | 2 fori M2 | verificato | 2.6 |
| Ampli I2S MAX98357A | 1 | pancia | 19.4 × 17.8 × 3 mm |  | verificato | 1.5 |
| Altoparlante 28 mm 8 Ω 1 W | 1 | pancia | Ø28 × 5 mm |  | standard | 0.8 |
| Inserti a caldo M2/M2.5/M3 + viti (M2 × 6 per gli STS3215, M2.5 × 6 per le squadrette) | 110 |  |  |  | standard | 5.5 |
| Cavo siliconico + connettori JST/Dupont | 1 | vedi tabella cablaggio |  |  |  | 4.0 |
| Filamento: PLA crema e corallo, PETG crema e grigio, TPU 95A | 1 | circa 750 g |  |  |  | 14.0 |
| **Totale** | | | | | | **408.0** |

## Da stampare e da fresare

51 file in `out7/`, 217 pezzi, circa 506 g di filamento. Al CNC: le 2 staffe delle spalle in alluminio 2 mm (sagoma piana in `shoulder_bracket_piano.dxf`, da specchiare per il lato destro) e la visiera in acrilico fumé 2 mm. `_sx` / `_dx` = lato sinistro / destro.

| File | Q.tà | Materiale | g | Come stamparlo |
|---|---:|---|---:|---|
| `antenna.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_back.stl` | 1 | PLA | 13.2 | PLA crema, faccia esterna sul piatto |
| `belly_badge.stl` | 1 | PLA | 0.4 | PLA corallo |
| `belly_main.stl` | 1 | PLA | 29.5 | PLA crema, apertura dietro sul piatto, supporti |
| `core.stl` | 1 | PETG | 82.9 | PETG, 4 pareti, 30% gyroid, fondo sul piatto |
| `core_lid.stl` | 2 | PETG | 6.4 | PETG o PLA crema, faccia sopra in basso |
| `core_tray.stl` | 1 | PETG | 4.1 | PETG, piatto |
| `ear.stl` | 2 | PLA | 2.2 | PLA corallo |
| `finger_a.stl` | 2 | PETG | 2.0 | PETG 100%, di piatto (ingranaggio a settore) |
| `finger_b.stl` | 2 | PETG | 2.7 | PETG 100%, di piatto (ingranaggio a settore) |
| `finger_pad_a0.stl` | 2 | TPU | 0.1 | TPU |
| `finger_pad_b0.stl` | 2 | TPU | 0.1 | TPU |
| `finger_pad_b1.stl` | 2 | TPU | 0.1 | TPU |
| `forearm_hb_dx.stl` | 1 | PETG | 6.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hb_sx.stl` | 1 | PETG | 6.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hf_dx.stl` | 1 | PETG | 6.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `forearm_hf_sx.stl` | 1 | PETG | 6.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `hand_body_dx.stl` | 1 | PLA | 5.1 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_body_sx.stl` | 1 | PLA | 5.1 | PLA, piano di taglio sul piatto, 4 pareti 25% |
| `hand_cover_dx.stl` | 1 | PLA | 1.4 | PLA, faccia esterna sul piatto |
| `hand_cover_sx.stl` | 1 | PLA | 1.4 | PLA, faccia esterna sul piatto |
| `hand_spacer_dx.stl` | 2 | PLA | 0.4 | PLA 100%, in piedi |
| `hand_spacer_sx.stl` | 2 | PLA | 0.4 | PLA 100%, in piedi |
| `head_frame.stl` | 1 | PETG | 14.1 | PETG 100%, piastra frontale sul piatto |
| `head_shell_back.stl` | 1 | PLA | 15.4 | PLA crema |
| `head_shell_main.stl` | 1 | PLA | 41.0 | PLA crema, apertura dietro sul piatto, supporti |
| `hubcap.stl` | 8 | PLA | 0.7 | PLA corallo |
| `idler.stl` | 6 | PETG | 8.0 | PETG 50%, di fianco |
| `motor_clamp.stl` | 2 | PETG | 0.6 | PETG 100% |
| `neck_collar.stl` | 1 | PLA | 1.8 | PLA corallo |
| `neck_coupler.stl` | 1 | PETG | 0.5 | PETG 100% |
| `neck_housing.stl` | 1 | Al | 9.3 | alluminio 6061 fresato da blocco 30 × 30 × 15 mm: sede dei 6800ZZ a h7, fori M2 |
| `neck_tblock.stl` | 1 | PETG | 1.6 | PETG 100% |
| `pan_deck.stl` | 1 | PETG | 1.2 | PETG 100%, di piatto |
| `shoulder_bracket_dx.stl` | 1 | Al | 19.8 | alluminio 5052 2 mm: taglio CNC della sagoma piana (shoulder_bracket_piano.dxf), poi piega a U |
| `shoulder_bracket_sx.stl` | 1 | Al | 19.8 | alluminio 5052 2 mm: taglio CNC della sagoma piana (shoulder_bracket_piano.dxf), poi piega a U |
| `shoulder_plate.stl` | 2 | Al | 7.3 | alluminio 2 mm: taglio CNC (shoulder_plate_piano.dxf, specchiare per il destro), piega a 90° della linguetta in basso |
| `spacer.stl` | 6 | PETG | 0.1 | PETG 100% |
| `speaker_bracket.stl` | 1 | PETG | 3.3 | PETG, di schiena, supporti sotto la tazza |
| `sprocket.stl` | 2 | PETG | 9.2 | PETG 50%, di fianco |
| `torso_plate.stl` | 1 | Al | 14.9 | alluminio 2 mm: taglio CNC della sagoma piana (torso_plate_piano.dxf) |
| `track_link.stl` | 138 | TPU | 0.8 | TPU 95A, 4 pareti, a lotti da 25 |
| `upper_arm_hb_dx.stl` | 1 | PETG | 6.0 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hb_sx.stl` | 1 | PETG | 6.0 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hf_dx.stl` | 1 | PETG | 6.0 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `upper_arm_hf_sx.stl` | 1 | PETG | 6.0 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `visor_acrylic.stl` | 1 | acrylic | 8.5 |  |
| `wrist_block_hb_dx.stl` | 1 | PETG | 5.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `wrist_block_hb_sx.stl` | 1 | PETG | 5.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `wrist_block_hf_dx.stl` | 1 | PETG | 5.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |
| `wrist_block_hf_sx.stl` | 1 | PETG | 5.3 | PETG, piano di taglio sul piatto, 4 pareti 40% |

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

Lo scheletro porta tutto, il guscio della pancia niente. Piastra base in alluminio sul telaio con 4 viti M3 negli inserti. Sopra: i due regolatori, uno per lato, l'IMU e l'ampli su distanziali in nylon M2.5 (l'alluminio conduce); il supporto stampato dell'altoparlante con 4 viti M2 da sotto: l'altoparlante entra a scatto nella tazza (3 dentini sul bordo; per toglierlo si allargano con un cacciavite piccolo), il ToF frontale si avvita sulla linguetta sopra. Pareti in alluminio: ogni servo spalla si avvita sulla sua parete con 4 viti M2 nella faccia posteriore; tra le pareti la piastra stampata del servo collo (2 viti M2 per lato) e in alto la sede in alluminio dei due 6800ZZ (1 vite M2 per lato). Le linguette delle pareti si avvitano alla piastra base con 2 viti M3 e dado per lato. Molle: gancio basso nell'aggancio del telaio, filo Dyneema dal gancio alto al perno a spalla avvitato nella squadretta folle del servo spalla (perno in alto con il braccio giù).

*Viteria:* 8 viti M3×8 (4 con dado), 18 viti M2×6, 2 viti a spalla M2.5, 12 distanziali in nylon M2.5

### 7. Guscio della pancia

Il guscio non regge niente: si infila dall'alto sopra lo scheletro, le squadrette delle spalle passano dai fori laterali e la sede del collo esce dal foro in alto. Il collare corallo lo blocca con 2 viti M2 nella flangia della sede del collo. Per aprirlo bastano queste 2 viti (più le 4 del coperchio posteriore).

*Viteria:* 2 viti M2×8

### 8. Coperchio posteriore della pancia

Interfaccia bus su 4 distanziali M2.5 dentro il coperchio, ESP32-S3 sotto. Due canali half-duplex: UART1 → bus ST (STS3215 e STS3032), UART2 → bus SC (SCS0009). Ogni regolatore alimenta il suo lato. Per braccio bastano 4 fili: V+, GND, DATA-ST, DATA-SC.

*Viteria:* 4 distanziali M2.5, 4 viti M2.5

### 9. Collo

Porta il servo collo al centro (posizione 2048) prima di montare la squadretta. Squadretta in alluminio sul servo, flangia sopra con 2 viti M2, tubo infilato dall'alto nei cuscinetti e bloccato nella flangia con un grano M3. I 7 fili passano dalla finestra in basso. Collare sopra la pancia, blocco a T in cima bloccato con l'altro grano M3; inserto a caldo M3 nel lato del blocco per il perno tilt.

*Viteria:* 2 viti M2×6, 2 grani M3×4, 1 inserto M3

### 10. Testa

Prima lo scheletro, che porta tutto: servo tilt avvitato con 2 viti M2 sulla guancia destra, 683ZZ nella sede della guancia sinistra. Display su 4 distanziali della piastra frontale (4 viti M2), XIAO sul ripiano con il microfono verso l'alto, camera nella tasca sopra il display. Monta lo scheletro sul collo: squadretta sul blocco a T con 2 viti M2, dal lato opposto la vite M3×14 passa nel 683 e si avvita nell'inserto del blocco a T. Il guscio non regge niente: si infila dal davanti, il display arriva a filo della finestra e 2 viti M2 da sotto lo fissano ai piedini dello scheletro. Visiera di acrilico fumé con biadesivo trasparente sul piano della faccia. Orecchie e antennina incollate, coperchio posteriore con 4 viti M2

*Viteria:* 6 viti M2×8, biadesivo trasparente

### 11. Pinze e polsi

Pinza: il servo pinza (STS3032) entra nel corpo mano dal lato aperto e si avvita con 2 viti M2 sulle due linguette (alto e barra sotto). Tre dita a punta tonda: un pollice sul dito A che chiude tra le due punte del dito B, ognuna con il suo gommino. Tiene fermi anche oggetti tondi e, chiudendo del tutto, prende anche cose sottili. Centra il servo, chiudi le dita, poi infila il dito A sull'albero: la squadretta a un braccio sta incassata nel dito, fissala con la vite centrale. Il dito B gira sulla vite M2×35 con il distanziale; i settori dentati devono ingranare con le dita chiuse. Chiudi il coperchio interno (il perno corto entra nel foro del dito A) con le due viti M2×35 (dadi incassati). Il servo di rotazione entra nel blocco polso con l'uscita in basso, 2 viti M2 sulle linguette (sono sulla giunzione: tengono anche le due metà). La mano si avvita alla squadretta di rotazione con 2 viti M2 + la vite centrale. Il cavo del bus esce di lato dalla mano e rientra nel polso: lascia un'asola che permetta ±90°.

*Viteria:* per lato: 2 viti M2×35 + dadi, 6 viti M2×6, squadrette dei servo

### 12. Avambracci e braccia

Gli STS3215 hanno due squadrette: quella con l'uscita e quella folle dietro. Ogni forcella si avvita su tutte e due con 4 viti M2.5, quindi niente perni stampati. Centra ogni servo (posizione 2048) prima di avvitare le forcelle. Avambraccio: le due metà si chiudono attorno alla parte alta del servo polso con 4 viti M2 nelle sue facce. Braccio: le due metà si chiudono attorno al servo gomito nello stesso modo; le gambe in alto vanno sulle squadrette del servo di apertura. I cavi passano in catena da un servo al successivo lungo il lato interno.

*Viteria:* per lato: 8 viti M2×6, 24 viti M2.5×6

### 13. Spalle e montaggio braccia

Staffa: taglia la sagoma piana dalla lamiera di alluminio da 2 mm (file DXF), sbava, piega le due guance a 90° in morsa. Avvita il servo di apertura tra le guance (4 viti M2 per guancia, il connettore esce dalla finestra dietro), poi la piastra della staffa sulla squadretta del servo spalla con 4 viti M2.5. Lascia un'asola di cavo di 40 mm sotto la staffa e proteggila con una guaina a spirale.

*Viteria:* per lato: 8 viti M2×6, 4 viti M2.5×6

### 14. Cablaggio e prima accensione

Tutti i servo escono con ID 1: prima di montarli assegna gli ID uno alla volta (programma di Feetech o libreria SCServo). Bus ST: 1 collo, 2 testa, 3–6 braccio sinistro (spalla, apertura, gomito, polso), 7–10 destro, 11 pinza sinistra, 12 pinza destra. Bus SC: 21 rotazione sinistra, 22 rotazione destra. Non mischiare STS e SCS sullo stesso bus. Prima accensione con alimentatore da banco limitato a 1 A, senza servo: controlla 5.0 V e i due 6.0 V. Poi un servo alla volta. Il firmware legge posizione, carico e temperatura di ogni servo circa 50 volte al secondo: confronta la posizione letta con quella comandata per accorgersi degli urti, stima il peso dell'oggetto in mano dal carico di spalla e gomito e, se è pesante, lo porta vicino al corpo prima di muoversi; se un servo scalda, appoggia il braccio.

