# G-Lock Team — Maze Rev 6 (`83.50 g`): Ghid Complet de Comandă, Conectare & Asamblare „Mură în Gură”

Acest document explică **exact, pas cu pas, fără nicio ambiguitate**, cum comanzi placa PCB, cum intră fiecare senzor/motor/conector în placa `GLock_SinglePCB_Rev6` (`84.0 × 82.0 × 0.80 mm`, 4 straturi Matte-Black ENIG) și în ce ordine asamblezi robotul de la cutia cu piese până la primul test de vacuum.

---

## 1. Cum se conectează fiecare piesă pe robot (Rezumatul celor 8 interfețe fizice)

Am reproiectat toate suporturile 3D și amprentele de pe placa PCB astfel încât **senzorii să intre direct pe pini în placă (ZERO fire tăiate/sertizate la senzori!)**, iar sub placă **niciun pin să nu atingă garnitura fustei de vacuum** (`0` suprapuneri verificate geometric):

### A. Cei `4×` Senzori IR Pulsați la `4 kHz` (`45L`, `45R`, `90L`, `90R`) — **ZERO FIRE!**
* **Ce piese ai în punga LCSC:**
  1. `Everlight IR204-A` (cod LCSC `C5129`) — LED emițător 3mm cu **lentilă transparent-albăstruie**.
  2. `Everlight PT204-6B` (cod LCSC `C5133`) — Fototranzistor 3mm cu **lentilă complet NEAGRĂ** (filtru de lumină ambientală). *Nu ai cum să le încurci vizual!*
* **Cum intră în capișonul printat `05B_TwinBarrel_IR_Hood` și în placa PCB (`J_IR_45L / 45R / 90L / 90R`):**
  1. Privești capișonul `05B` **din spate** (cu țevile îndreptate înainte spre perete):
     * În **țeava din STÂNGA** împingi dioda **ALBĂSTRUIE (`IR204-A`)** până se oprește umărul ei în pragul interior.
     * În **țeava din DREAPTA** împingi fototranzistorul **NEGRU (`PT204-6B`)** până se oprește în prag.
  2. **REGULA DE AUR PENTRU POLARITATE (identică la toți cei 4 senzori!):**
     * **Ambele picioare LUNGI stau în EXTERIOR (`Pinul 1` cu chenar alb pătrat pe PCB și `Pinul 4`)!**
     * **Ambele picioare SCURTE (partea teșită a lentilei) stau în INTERIOR (`Pinul 2` și `Pinul 3`, lângă peretele despărțitor dintre țevi)!**
  3. Îndoi cele 4 picioare la `90°` în jos, câte unul prin fiecare din cele **4 tuburi verticale izolate** ale piesei printate `05B` (imposibil să se atingă între ele chiar și la impact de `4 G`!).
  4. Așezi capișonul pe placa PCB: cele 4 picioare intră direct în găurile aurite `1, 2, 3, 4` (`J_IR_*`), strângi **1× șurub `M2×6`** în gaura din spate, lipești cele 4 piciorușe pe spatele plăcii și tai sârma rămasă la ras cu șficul!

| Pin `J_IR_*` | Formă Pad pe PCB | Ce picior intră aici | Semnal Electric |
| :--- | :--- | :--- | :--- |
| **Pin 1** (Stânga ext.) | **Chenar Alb Pătrat** | `IR204-A` (Albăstrui) — **Picior LUNG (`Anod +`)** | `+5.11V` prin rezistența `47 Ω` (`77.5 mA` puls `35 µs`) |
| **Pin 2** (Stânga int.) | Cerc aurit | `IR204-A` (Albăstrui) — **Picior SCURT / Teșit (`Catod -`)** | Drenă MOSFET `2N7002` (`Q_IR_*`, comandat la `4 kHz`) |
| **Pin 3** (Dreapta int.) | Cerc aurit | `PT204-6B` (Negru) — **Picior SCURT / Teșit (`Colector C`)** | `+3.3V` curat |
| **Pin 4** (Dreapta ext.) | Cerc aurit | `PT204-6B` (Negru) — **Picior LUNG (`Emitor E`)** | Pin `ADC` `STM32G474` + `2.2 kΩ` la `GND` (mai aproape = tensiune mai mare!) |

---

### B. Cei `2×` Senzori Laser `ToF` din Față (`Pololu #3692` `VL53L4CD` — `0L` și `0R`) — **ZERO FIRE!**
* Fiecare modul `Pololu #3692` vine în pungă cu o **baretă standard de `1×7` pini `2.54 mm`**.
* Am coborât centrul optic la `Z = 14.80 mm` cu înclinare `+6.5°` în sus (raza inferioară atinge podeaua abia la `339 mm > 300 mm` celula RRC!), astfel încât **bareta de 7 pini din pungă ajunge direct din placa de bază în plăcuța Pololu**:
  1. Prinzi suportul printat `05A_Front_ToF_Tower` pe față cu **2× șuruburi `M2×6`**.
  2. Bagi bareta `1×7` pini în `J_TOF_0L` (respectiv `J_TOF_0R`), cu plasticul negru așezat pe placa de bază.
  3. Așezi plăcuța `Pololu #3692` pe pini, cu **senzorul negru `VL53L4CD` îndreptat spre FAȚA robotului (`+Y`)** și cele 2 găuri M2 sus.
     * *Verificare vizuală instantanee:* pinul scris **`VIN`** pe plăcuța Pololu intră **exact în Pinul 2 PĂTRAT (`3V3`)** de pe placa noastră!
  4. Prinzi partea de sus a plăcuței Pololu în suportul `05A` cu **2× șuruburi `M2×6`** (îi fixează automat unghiul de `+6.5°`) și lipești cei 7 pini sus și jos!

---

### C. Cele `2×` Motoare `Pololu #4787` (`15:1 HPCB 6V`) + Encoderele `Pololu #3081` (`Stânga / Dreapta`)
1. **Pe banc, înainte de montare în robot:**
   * Bagi plăcuța verde `Pololu #3081` pe spatele motorului `#4787` astfel încât cele 2 lamele de alamă ale motorului să iasă prin fantele `M1` și `M2`, apoi le lipești cu fludor.
   * Împingi rotița magnetică neagră pe axul din spate lăsând **`~0.5 mm` distanță** față de senzorii negri de pe plăcuță (pui o bucățică de carton subțire/carte de joc între plăcuță și rotiță când o apeși, apoi scoți cartonul).
2. **Cele 6 fire flexibile (`~22 mm`, siliconice `26–30 AWG`) de la fiecare `#3081` la PCB:**
   * **`M1` și `M2`** -> se lipesc direct pe **cele 2 paduri mari aurite SMD de deasupra plăcii**: `M_L (1, 2)` în stânga și `M_R (1, 2)` în dreapta (*nu trec găuri pe sub placă!*).
   * **`VCC`** -> **`Pin 1 [PĂTRAT = 3V3]`** în `J_ENC_L` / `J_ENC_R`.
   * **`GND`** -> **`Pin 2 [GND]`** în `J_ENC_L` / `J_ENC_R`.
   * **`OUT A`** -> **`Pin 3 [ENC_A]`** în `J_ENC_L` / `J_ENC_R`.
   * **`OUT B`** -> **`Pin 4 [ENC_B]`** în `J_ENC_L` / `J_ENC_R`.
3. Așezi motoarele în carcasele blindate `02_Pod_Left` și `03_Pod_Right` (care etanșează 100% pinioanele de alamă contra prafului!), le strângi pe PCB cu câte `4× M2×8`, bagi butucul CNC din aluminiu pe axul în `D` și strângi șurubul fără cap `M3×6` exact pe fața teșită a axului!

---

### D. Turbina de Vacuum `EDF` (`HappyModel EX1202.5 8000KV` + `HQProp 35mm` + `FlyingRC Mini 40A AM32 ESC`)
1. Prinzi statorul motorului `EX1202.5` în centrul piesei `01_EDF_35mm_EX1202_Venturi_Duct` cu cele `4× șuruburi M2×5` (cercul `9×9 mm`), scoțând cele 3 fire ale motorului prin fanta laterală din dreapta (`+X`). Apeși elicea `HQProp 35mm` pe axul de `1.5 mm`.
2. **Suport Snap-In fără lipici pentru ESC:** Pe flancul drept al ductului `01_EDF` este modelat direct un buzunar vertical ventilat. Glisezi plăcuța `FlyingRC Mini 40A AM32 ESC` în acel buzunar (*NU o îmbrăca în tub termocontractibil închis — are nevoie de aer liber pe MOSFET-uri!*).
3. Tai mufa mică a motorului `EX1202.5` și lipești cele 3 fire pe padurile **`A, B, C`** ale ESC-ului în orice ordine (dacă suflă în sus în loc să tragă aer în jos, inversezi oricare 2 fire sau bifezi *Reverse* în configuratorul AM32).
4. Legi cu **4 fire scurte (`~12 mm`)** intrarea ESC-ului la cele **4 paduri mari SMD aurite `J_ESC`** de lângă el:
   * `ESC [V+]` -> **`J_ESC Pad 1` (chenar alb pătrat = `VBAT_SW`)**
   * `ESC [V-]` -> **`J_ESC Pad 2` (`GND` Putere)**
   * `ESC [S]`  -> **`J_ESC Pad 3` (`EDF_DSHOT` `PB14`)**
   * `ESC [G]`  -> **`J_ESC Pad 4` (`GND` Semnal)**
   *(Condensatorul electrolitic Low-ESR de `470 µF / 25V` `C_ESC` este deja montat pe placa PCB fix lângă `J_ESC`!)*

---

### E. Bateria `2S LiHV`, Pornirea fără scânteie (`SW_PWR`), Arbitrii RRC (`J_ANNEX` / `JP_KILL`) și Debug (`J_SWD` / `J_USB` / `J_UART`)
* **Bateria (`GNB 380mAh 2S HV` `22 g` pt. cursă / `GNB 530mAh 2S HV` `26 g` pt. antrenament):** culcată în `04_Universal_Battery_Cradle` (prins cu `4× M2×6` peste podurile motoarelor — formează arcul structural care rigidizează placa de `0.8 mm` de `155×`!), mufa galbenă `XT30` intră în **`J_BATT`** (dreapta-spate).
* **Comutator Pornire / Oprire (`SW_PWR`, dreapta-față, `1×2` pini `2.54 mm`):**
  * **Jumper SCOS** = Robot `100% OPRIT` (`0 µA`), poți lăsa bateria cuplată în siguranță.
  * **Jumper PUS** = Robot `PORNIT` prin circuitul `RC Soft-Start` (`2× AOD403` `70 A`, zero scânteie la cuplare!).
* **Start / Stop Arbitri RRC 2027 (`J_ANNEX` `1×3` + `JP_KILL` `1×2`, aripa stângă):**
  * **Acasă / la antrenament:** pui un căpăcel jumper pe **`JP_KILL`** (ține `PB13 = 3.3V` armat) și pornești din butonul `START`.
  * **La concurs (RRC Buzău):** **scoți** jumperul de pe `JP_KILL` și bagi cablul cu 3 fire al receptorului oficial în **`J_ANNEX`** (`Pin 1 Pătrat = 3V3`, `Pin 2 = GND`, `Pin 3 = Semnal Start/Stop` -> oprește motoarele + turbina în `< 10 µs`!).
* **Programare & Descărcare Blackbox CSV (marginea din spate, complet liberă):**
  * **`J_SWD` (`1×5` `2.54 mm`)**: `1 [Pătrat] = 3V3`, `2 = SWDIO`, `3 = GND`, `4 = SWCLK`, `5 = NRST` -> conectat la `STLINK-V3MINIE`.
  * **`J_USB` (`USB-C`)**: cablu USB-C direct la laptop -> trimiți litera `'D'` în Serial Monitor (`921600` baud) și descarci tot zborul la `500 Hz` în format `.csv` sincronizat cu culorile LED-ului RGB `WS2812B` de pe filmarea slow-motion cu telefonul!
  * **`J_UART` (`1×4` `2.54 mm`)**: `1 [Pătrat] = 3V3`, `2 = GND`, `3 = TX (PB10)`, `4 = RX (PB11)` -> opțional modul Bluetooth/WiFi (`ESP32-C3 SuperMini` / `JDY-31`).

---

## 2. Setări Exacte Comandă JLCPCB (pentru sponsorizare / comandă directă)

1. Încarci pe `https://cart.jlcpcb.com/quote` arhiva:
   `PCB_Gerbers_KiCad_BOM/JLCPCB_GLock_SinglePCB_Rev6_4Layer_08mm_Gerbers.zip`
2. Selectezi:
   * **Layers:** `4`
   * **PCB Thickness:** **`0.8 mm`**
   * **PCB Color:** `Matte Black` (arată spectaculos pe YouTube și absoarbe reflexiile IR!)
   * **Surface Finish:** **`ENIG`** (aurire chimică — paduri perfect plane pentru `ICM-42688-P` și lipire foarte ușoară cu letconul!)
   * **Stackup:** `JLC04081H-3313` (standard JLCPCB `0.8 mm`)
3. Activezi **PCB Assembly (PCBA)**:
   * **PCBA Type:** `Economic`  |  **Assembly Side:** `Top Side`  |  **PCBA Qty:** `2` (sau `5`)
   * Încarci `JLCPCB_PCBA_HYBRID_Only3Chips_BOM.csv` și `JLCPCB_PCBA_HYBRID_Only3Chips_CPL.csv` -> fabrica îți lipește milimetric cele 3 piese fine QFN/HTSSOP (`U2 ICM-42688-P`, `U5 DRV8874`, `U6 DRV8874`), iar restul pieselor mari `0805` vin în punga LCSC (`LCSC_BOM_REV6_HYBRID_0805_and_IR_2Robots.csv`)!
