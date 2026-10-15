# Az ESP-FC drónprojekt mérnöki fejlesztéstörténete

**Vizsgált időszak:** 2026. augusztus 1. – 2026. október 11-i munkapéldány.  
**Ág:** `pwm_change`. **Legújabb commit:** `fdbd120fa8c3751347600aba4619db89cc2e64dd`, 2026-10-08 14:19:53 +02:00.  
**Módszer:** helyi Git-történet, ágak, reflog, forráskód, konfiguráció, tesztek, fejlesztési dokumentumok, buildnaplók és visszaállítási mentés összevetése. A jelentés készítése nem módosította a firmware-t, nem alkalmazott beállításokat a drónon és nem végzett feltöltést.

## Forráskritika és olvasási útmutató

A jelentés nem a beszélgetések rekonstrukciója. A dokumentumokba korábban bekerült felhasználói méréseket **dokumentált beszámolóként**, nem saját mérésként kezeli. A Downloads könyvtárban megnevezett összes repülési CSV, videó és a teljes beszélgetési archívum nincs beemelve ebbe az elemzésbe. A korábbi repository-jelentésekben szereplő logstatisztikákat az adott jelentés eredményeként idézem; nem állítom, hogy most újrafuttattam az elemzésüket.

Bizonyítéktípusok:

- **[K] Közvetlen:** olvasott forrás, Git-diff, konfiguráció, teszteredmény vagy archivált dokumentum.
- **[D] Dokumentált megfigyelés:** a repository-jelentés egy akkori hardveres mérést vagy felhasználói megfigyelést rögzít. A nyers mérés külön ellenőrzése nélkül ennél erősebb állítás nem indokolt.
- **[É] Értelmezés:** az igazolt változtatásokból következő mérnöki magyarázat, nem önállóan megmért ok-okozat.
- **[?] Hiány:** az adat vagy az esemény pontos ideje nem rekonstruálható. A repository alapján a motiváció nem állapítható meg egyértelműen.

A dátumok sem azonos erősségűek. A commit dátuma verziórögzítést bizonyít; a log `LastWriteTime` fájlrendszer-idő, amely másolással megváltozhat; egy firmware fordítási ideje nem bizonyít feltöltési időt. Egy október 6-i commit szeptemberi és októberi munkát egyaránt tartalmaz. Ahol nincs külön commit, a szakaszolás dokumentumok és buildnaplók alapján történik.

Az ellenőrizhető kísérőanyagok:

- [Git-adatok, ágak, reflog](history/2026-08-onward/git-context.txt).
- [A vizsgált időszak összes elérhető commitja, HEAD-ős jelöléssel](history/2026-08-onward/commits.csv): 37 commit, közülük csak három a jelenlegi ág saját, időszakba eső őse.
- [Verziókezelt fájlok jegyzéke](history/2026-08-onward/tracked-files.txt).
- [Első gyro-módosítás](history/2026-08-onward/01-gyro-changes.txt), [összegyűjtött bővítések](history/2026-08-onward/02-expanded-changes.txt), [visszaállítás és újbóli fejlesztés](history/2026-08-onward/03-rollback-and-rebuild-changes.txt).
- Ugyanebben a könyvtárban az `*-control.patch` fájlok a vezérlés, mixer, driver, időzítés és tárolás tényleges fontos diffjeit őrzik.
- [125 helyi build-/tesztnapló eredménysorai, időbélyege és SHA-256 azonosítója](history/2026-08-onward/build-test-log-evidence.json).
- [23, a jelenlegi ágból törölt történeti dokumentum változatlan szövege](history/2026-08-onward/historical-notes.md), a `fe36de3` commitból.
- [Visszaállítási mentés eredete és további auditok](history/2026-08-onward/rollback-backup-evidence.txt).
- [A jelentés készítésekor meglévő, nem commitolt forrásdiff](history/2026-08-onward/04-uncommitted.patch).

Az evidencia újragyűjtésére szolgáló [helyi script](history/collect_2026_evidence.py) csak olvasó Git-műveleteket végez, és a jelentés bizonyítékkönyvtárába ír. Újbóli futtatása már az akkori munkapéldányt fogja rögzíteni.

## 1. Kiinduló állapot 2026 augusztusában

**[?] A saját drón augusztus 1-i állapota nem állapítható meg a helyi projektág történetéből.** Nincs augusztusi saját projektcommit, dátumozott kapcsolási rajz vagy telepített konfigurációmentés, amelyből ezt vissza lehetne állítani. Nem rendelhető bizonyítottan augusztushoz sem Xbox-vezérlő, sem RadioMaster, sem az ESP32-S3 fizikai beépítése.

**[K] Az elérhető upstream ágakban vannak augusztusi commitok**, például `ba93f25` (08-01, kódrendezés), `a25a2bf` (08-24, runaway-takeoff prototípus), `0a0907a` (08-27, chipazonosító naplózása), `0881b1b` (08-31, MSP 1.48 kompatibilitás). A `merge-base --is-ancestor` ellenőrzés szerint ezek **nem ősei** a jelenlegi projekt-HEAD-nek. Jelenlétük a klónozott tárolóban nem saját fejlesztési esemény és nem bizonyítja telepítésüket.

Az első biztos helyi kezdőpont a szeptember 24-i reflog: a repository klónozása után egy korábbi ESP-FC alapállapot, `120a1a6`, kiválasztása történt. Az előző időszakból csak ennyi szükséges háttér: a projekt egy meglévő ESP-FC implementációra épült, saját receiver-, PID-, mixer-, platform- és Betaflight-kompatibilitási réteggel.

**[É] A későbbi dokumentumokból rekonstruálható munkacél:** az eredeti drón egyes perifériáinak újrahasznosítása ESP-alapú repülésvezérlővel. A ténylegesen kidolgozott részek a különálló gyro/accel/mag/baro integráció, az ismeretlen UART FLOW modul, az IR panel és a saját motorvezérlők bemeneti jelének értelmezése. A teljes kereskedelmi drón típusa, eredeti kapcsolási rajza, kameramodul-azonosítója és motorvezérlő firmware-e nem bizonyított repository-adat.

## 2. Teljes kronológiai fejlesztési idővonal

Az alábbi szakaszoknál a naplóidővel jelölt dátum **nem önálló commitdátum**. Az egyes tesztszámok változó tesztkészletekre vonatkoznak; nem mind a teljes repository tesztjei.

### 2.1. Augusztus – szeptember 23.: bizonyítékhiány a saját építésről

**Cél/hipotézis/változtatás/indok:** a saját hardverre nem rekonstruálható. **Teszt/eredmény:** nincs dátumozott saját bizonyíték. **Probléma:** az upstream történet könnyen összekeverhető a saját munkával. **Következő döntés a jelentésben:** csak a saját ágba ténylegesen bekerült változtatásokat nevezzük saját implementációnak. Az upstream 37 soros teljes listáját külön melléklet őrzi.

### 2.2. Szeptember 24.: önálló L3G4200D gyro támogatás

**Dátum/commit:** reflog szerint klónozás 19:49:32; `120a1a6` checkout 19:50:05; `l3g4200d-support` ág 19:50:18; `b10b4285b76c10dbbe54c2846e75c84444a1070f` 20:14:29, „Add L3G4200D gyro support”.

**Cél:** a meglévő gyroabsztrakcióba valódi L3G4200D mérést bekötni. **Hipotézis:** az MPU-alapú általános skálázás nem alkalmazható változatlanul erre a szenzorra. **Változás:** új driver, detektálás, saját `getGyroScale()`, 800 Hz ODR, accel nélküli eszközkezelés. **Indok:** 0,070 °/s/LSB érzékenység és a külön accelerometer szükségessége.

**Teszt:** négy driveres teszt; pontos olvasási hossz, előjeles dekódolás, regiszterírások, skálázás. **Eredmény:** kompatibilis platformverzióval ESP32 build sikerült. **Probléma:** az automatikusan feloldott újabb Arduino/platform kombináció meglévő RMT/EspWire/flash kódot nem fordított; a teljes native suite Windows Print/String túlterhelési hibán akadt el. **Következő döntés:** kompatibilis platform és célzott hosttesztek használata. Forrás: `docs/L3G4200D.md`, `01-gyro-*`.

### 2.3. Szeptember 24. este: külön LSM303DLHC gyorsulásmérő

**Dátum:** `.pio/lsm303dlhc-*.log` 20:35–20:40; a változás később a `fe36de3` gyűjtőcommitban jelenik meg. **Cél:** az önálló gyro mellé tényleges gyorsulásmérés, gravitáció és attitude fusion biztosítása. **Hipotézis:** a kombinált MPU-feltételezés szétválasztásával megoldható a támogatás a többi driver eltörése nélkül.

**Változás/indok:** `AccelDevice`, `AccelLSM303DLHC`, külön `accelDev`, 400 Hz és 12 bites ±2 g kezelés. **Teszt/eredmény:** a dokumentált 11 tesztes szenzorkészlet és ESP32 build sikeres. **Probléma:** az LSM303DLHC accelnek nincs a driver által használható egyedi WHO_AM_I; a mágneses oldal családszignatúráját csak korlátozott bizonyítékként lehet használni. **Következő döntés:** külön accel/mag detektálási és konfigurációs út.

### 2.4. Szeptember 27.: barométer, magnetométer, magasságút

**Dátum:** baro/mag naplók 16:44–17:31. **Cél:** BMP085/BMP180 kompenzált nyomás és a külön mágneses szenzor használata. **Hipotézis:** a koefficiens-bájtsorrend és a konverziós idő kezelésének hibája torzíthatja az eredményt. **Változás:** BMP kalibráció big-endian olvasása; OSS=3, 25 550 µs nyomáskonverzió; 4550 µs hőmérséklet; mag X/Z/Y sorrend és külön Z-skála.

**Teszt:** Bosch referenciaértékek, hibás/rövid olvasás, szenzorütemezés; 21, majd 23 célzott teszt. **Eredmény:** ESP32 build és a célzott készlet sikeres. **Probléma:** a nyomás érvényessége nem jelent centiméterpontosságú talajtávolságot; az altitude-kijelzés több szűrőn és baseline-on megy át. **Következő döntés:** az útvonal külön követése a `BARO-ALTITUDE-TRACE.md` dokumentumban.

### 2.5. Szeptember 27–28.: FLOW UART vétel, még vezérlés nélkül

**Dátum:** FLOW build 09-27 18:05; akkumuláció 09-28 17:47–17:48. **Cél:** ismeretlen modul adatainak determinisztikus beolvasása. **Hipotézis:** a 14 bájtos csomagban két előjeles tengely és ezek ismétlése található, de a fizikai egység és a többi mező jelentése ismeretlen.

**Változás:** külön UART funkcióbit `131072`, RX-only porttulajdonlás, 64 bájtos feldolgozási keret, `77 0E ... 99` parser, időtúllépés, diagnosztikai számlálók; később 64 bites összegzés és `flow_reset`. **Indok:** előbb reprodukálható nyers mérés kell, nem közvetlen motorbefolyásolás. **Teszt/eredmény:** 29, majd 33 szenzor/device teszt; ESP32 build. A 25 Hz kezdetben szintetikus teszt és példakimenet, a dokumentum későbbi kiegészítése már felhasználó által működőnek jelentett UART1/25 Hz állapotot rögzít. **Probléma:** nincs igazolt checksum vagy minőségmező. **Következő döntés:** kontrollált elmozdulások és kumulatív mezővizsgálat.

### 2.6. Szeptember 28–29.: diagnosztikai mozgásbecslés és mérési eszközök

**Dátum:** phase2 09-28 18:37; calibration 19:15; timed stream 09-29 11:14–11:16; packet diagnostics 12:24. **Cél:** elkülöníteni a nyers adatot, biast, feltételezett sebességet és a mérési időzítést. **Hipotézis:** képkockánkénti elmozdulásként kezelhető jelből magasság és idő segítségével képezhető sebesség; ezt még igazolni kell.

**Változás:** `MotionEstimator`, világkoordinátás gyorsulás, nulla-kalibráció, kézi magasság-override, korlátos stream/capture és csomagablak-statisztika. **Teszt:** 52, 65, 71 célzott teszt. **Eredmény:** diagnosztikai lánc és ESP32 build működik; nem került automatikusan a PID-be. **Probléma:** az első tengelyelőjel-feltételezést később felülírja az új dokumentáció; a képfolyam egysége továbbra sem szenzorgyártói adat. **Következő döntés:** kis hatású DIRECT szabályozó, mérhető előjelekkel.

### 2.7. Szeptember 29.: FLOW HOLD V1

**Dátum:** hold naplók 14:14–14:19. **Cél:** X FLOW jelből korlátos roll-célszögeltolás. **Változás:** bias → deadband → aluláteresztő → gain → szögkorlát; ANGLE célértékéhez hozzáadás; armed/RX/throttle/frissesség/pilotkapuk. **Hipotézis:** a nyers jel visszacsatolása vizsgálható anélkül, hogy hiteles m/s skálát állítanánk.

**Teszt:** 92/92 célzott teszt, valódi controller/mixer integrációs esetekkel. **Eredmény:** ESP32 build 1 002 197 bájt flash és 84 192 bájt RAM; alapból kikapcsolva. **Probléma:** csak egy tengely, ismeretlen fizikai skála; a hostteszt nem igazolja a lebegést. **Következő döntés:** két tengely és önálló pilot override.

### 2.8. Október 1. délelőtt/délután: V2, S3, capture, tárolás

**Dátum:** V2 13:33–13:38; capture 13:55–13:56; persistence 14:25; startup 14:40. **Cél:** X/Y külön kezelés, újraindításálló beállítások, megbízható diagnosztika és automatikus induló biasbecslés. **Változás:** X→roll, Y→pitch; swap és source-invert; két szűrő; céltenge­lyenkénti override; EEPROM bővítések; 100 mintás startup-kalibráció.

**Teszt/eredmény:** V2 106/106, perzisztencia 119/119; ESP32-S3 build a 16 MB flash táblával. **Probléma:** a ram-only kalibrációt és a tartós gainbeállítást külön kell kezelni; egy eltárolt gain nem hitelesít fizikai előjelet. **Következő döntés:** külön SI-egységű becslési út és PI mód. Az S3-ra való fizikai átszerelés pontos napja nem következik a sikeres targetbuildből.

### 2.9. Október 1. este: IR, VELOCITY_PI, transzlációvalidáció, magasság

**Dátum:** IR 18:26–18:27; velocity 19:05–19:06; translation 19:59–20:02; height 22 óra körül. **Cél:** FLOW forgási összetevőjének elkülönítése és a sebességbecsléshez használható magasság. **Változás:** integrált gyroablak, 2×2 forgási együtthatómátrix, per-frame velocity PI, relatív baro/IMU magasság, felszállási kapu, Blackbox 63–68. IR külön, megfigyelő funkció.

**Hipotézis:** a bias, forgás és magasság explicit kezelése mérhetőbb, mint pusztán DIRECT gain növelése. **Teszt/eredmény:** IR 143; velocity 164; translation 170; height 188 célzott teszt. **Probléma:** a barométer nem valódi padlótávolság-mérő; a forgás–transzláció szétválasztás és skála nincs pusztán szintetikus teszttel fizikailag hitelesítve. **Következő döntés:** további magasság- és időzítési diagnosztika. A későbbi visszaállítás célja ehhez a korszakhoz kapcsolódik.

### 2.10. Október 2.: magasságreplay, I2C-frissesség, AIRMODE-aktiválás

**Dátum:** naplóidők és a `fe36de3`-ban őrzött dokumentumok. **Cél:** a zajos/lassú magasságjel és a megmaradó régi IMU-adat kockázatának vizsgálata. **Változás:** ground-window és megfigyelő javítások, valódi mérési fixture visszajátszása; I2C teljes tranzakció ellenőrzése, SCL/deadline/recovery; szenzorfrissességi számlálók és disarm interlock; külön AIRMODE-kapu a velocity holdhoz.

**Indok:** egy sikertelen driverolvasás nem szabad, hogy új mérésként folytassa a szabályozást. **Teszt/eredmény:** I2C 344/344; AIRMODE-kiegészítés 346/346; sikeres S3 build. **Probléma:** a szoftveres védelem nem bizonyítja az elektromos buszhiba eredetét. Az AIRMODE-aktiválás engedte a velocity holdot a normál felszállási magasságkapu nélkül, de ANGLE továbbra is kellett. **Következő döntés:** repülési adatok és korrigáló parancsok részletesebb követése. Ezek a változtatások nem mind maradtak meg a mai ágban.

### 2.11. Október 3.: magasság-, cache-, authority- és FLOW guard-változtatások

**Cél:** az érvényességi kiesések, magasságváltások és motorhatár miatti követési hibák szétválasztása. **Változás:** `HEIGHT-GROUND-CALIBRATION`, `HEIGHT-STARTUP-GROUND`, `FLOW-HEIGHT-FALLBACK`, `FLOW-VELOCITY-PERSISTENCE`, `FLOW-RELIABILITY-AUTHORITY`, `FLOW-GUARD-RECOVERY`; pontos collective-intervallumra épülő korai QUADX-allokálás, és új időzítési/authority diagnosztika.

**Hipotézis:** a jó velocity cache rövid idejű megtartása és a telítési tartomány helyes használata megszüntethet indokolatlan vezérlési kieséseket. **Teszt:** kapcsolódó `.pio/ground-*`, `fallback-*`, `persistence-*`, `reliability-*`, `flow-guard-*` naplók. **Eredmény:** a tesztelt szoftverutak működtek; az archivált flight review továbbra is módválasztási és attitude/rate követési problémákat mutatott. **Probléma:** többféle változtatás, több konfiguráció és nem szinkronizált felvételek mellett nincs egyetlen bizonyított repülési gyökérok. **Következő döntés:** FLOW_ROLL és tényleges vezérlési időzítés mérése.

### 2.12. Október 4.: időzítés, attitude, I-term és RMT parancsátadás

**Dátum:** FLOW_ROLL 09:35–09:36; CONTROL_TIMING 11:34–11:37; timing fix 12:33–12:34; attitude 14:01; I-term 14:32–14:33; motor-output 14:47–14:49; mapping 20:35–20:41.

**Cél:** a névleges frekvencia helyett tényleges sample/PID/output időköz és frissesség; a rate és attitude integráció konzisztenciája; disarm és motorcsatornák ellenőrzése. **Változás:** mért gyro-sample-dt I/D/F-hez és szűrőkhöz; korlátos queue-drain; ISR ébresztési flag inicializálása; AHRS új minta/dt kezelése; telítéskor I leépülés; atomikus RMT pulse slot.

**Teszt/eredmény:** több teljes native futás; attitude-változat 372/372, RAM 257 224, flash 1 064 069 bájt. **Probléma:** a sikeres build nem bizonyít propelleres stabilitást; a PWM impulzusismétlés nem a software `apply()` időpontja. **Következő döntés:** közös rate→motor lánc audit, mechanikai és elektromos bizonytalanság külön kezelése.

### 2.13. Október 5.: közös roll/pitch/yaw parancslánc audit

**Dátum:** az archivált `RATE-MOTOR-CHAIN-AUDIT.md` saját dátuma 2026-10-05. **Cél:** kimutatni, hogy a PID előjele helyesen jut-e a négy motor szoftverparancsába. **Hipotézis:** esetleges mixer-inverzió vagy csatornacsere magyarázhatná az instabilitást. **Változás:** elemzőeszköz és JSON-riport; firmware-változtatás nem történt e feladatban.

**Teszt/eredmény:** hét kiválasztott korai logablakban 100% előjel-egyezés a megvizsgált nem-kis roll/pitch/yaw értékeken; három Python egységteszt. **Probléma:** a szoftverparancs helyes előjele nem bizonyít tényleges thrustot, motorforgásirányt vagy késleltetést. Egy rate-only ablakban is szerepel jelentős követési hiba felső motortelítés nélkül. **Következő döntés:** nem indokolt automatikusan a FLOW-ra vagy kizárólag ANGLE-re visszavezetni a jelenséget.

### 2.14. Október 6.: gyűjtőcommit, PWM 416 audit, disarm audit, rollback

**Commit:** `fe36de3d227246ff13bc77b07b37f2c020992ce8`, 12:25:46, „ impelemnted”; 176 fájl, 19 513 hozzáadott és 359 törölt sor. **Ág:** `pwm_change` checkout 12:26:11. A commit üzenete önmagában nem dokumentálja a sok részfeladat motivációját.

**Cél a PWM-auditban:** összevetni a korábbi, dokumentált kb. 416 Hz/1–2 ms jelcsaládot az ONESHOT125/2000 Hz útvonallal. **Változás:** opt-in CLI-recept, ellenőrzés és encoder-tesztek; az audit nem írt új PWM-backendet. **Eredmény:** a meglévő driver képes a névleges 416 Hz PWM-beállításra. **Probléma:** ISR-rel újraindított impulzusok, ismeretlen restart-gap; a protokollilleszkedés nem bizonyított instabilitásjavítás.

**Disarm-audit:** M2/M4 fizikai indulásról szóló beszámoló mellett minden CLI motorparancs 1000 volt. A forrásban nincs igazolt tilt→frontmotor disarm-bypass; a szándékos MSP motorteszt felülírása külön út. Tíz hostteszt ment át; az elektromos jel nem lett megmérve.

**Rollback bizonyítéka:** `backups/before-pre-oct02-restore-20261006-151848`. A visszanyert tree `6ee75dc3ec34a58f476c4df4725fc83e66a92064`; a loose object helyi mtime-ja 2026-10-01 23:57:16. A provenance kifejezetten közli: ez nem dátumozott commit és nem bizonyíték a telepített firmware-re. Az eredeti HEAD `fe36de3`, a teljes akkori nem ignorált állapot ZIP-ben maradt meg. **Értelmezés:** a visszaállítás érdemi visszalépés a vezérlési architektúrában, nem csak FLOW-kód törlése.

### 2.15. Október 7.: külön RC és yaw deadband

**Dátum:** `.pio/rc-deadband-*` 12:14–12:16. **Cél:** a Configuratorban külön állítható yaw deadband tényleges feldolgozása és tárolása. **Gyökérok:** a yaw byte korábban eldobásra került, visszaolvasáskor nulla ment, a generikus deadbandet alkalmazta mindhárom tengely és a Blackbox mindkét headermezője.

**Változás:** `input_yaw_deadband`, külön MSP út, raw RC visszajelzés, schema8 migráció. **Teszt/eredmény:** 316/316 teljes native teszt, S3 build. **Probléma:** a deadband megszüntethet középeltolódás miatti kis parancsot, de ebből nem következik az összes yaw-instabilitás megoldása. **Következő döntés:** mixer-authority vizsgálata. A naplókból nem szabad ezt a munkát automatikusan október 6-i rollback-eredménynek nevezni.

### 2.16. Október 8.: új motorallokátor, A/B kapcsoló, commit

**Dátum:** allocator build 09:34; A/B build 13:37 és teszt 13:40; `fdbd120` commit 14:19:53. **Cél:** a differenciális roll/pitch/yaw kérést lehetőleg collective-eltolással megtartani, majd összehasonlíthatóvá tenni a legacy útvonallal.

**Változás:** `MotorAllocation.h`, production mixer integráció, MOTOR_ALLOCATION debug69, `mixer_attitude_priority` és schema9. **Teszt/eredmény:** 327, majd 332 teljes native teszt; S3 build. A commit üzenete „pwm added, works okay, but drifts”: ez fejlesztői megjegyzés, nem kvantitatív repülési validáció. **Probléma:** a korábbi rollback miatt a commit nem pusztán új funkciókat ad: `fe36de3`-hoz képest 151 fájlban 1253 hozzáadott és 8309 törölt sor is szerepel. **Következő döntés:** DIRECT út felülvizsgálata, külön változtatásként.

### 2.17. Október 8. 14:34-es naplónyom, október 11-én még nem commitolt DIRECT javítás

**Cél:** nem újra megírni a már létező V2-t, hanem azonosítani a valóban hiányzó részeket. **Változás:** előjeles X/Y gain engedélyezése; hibás frame esetén régi parser-minta azonnali invalidálása; explicit activity/sample/override telemetriaaliasok. **Teszt/eredmény:** 336/336, S3 build. **Probléma:** a pozitív gainnel korábban működő beállítások megőrzése és az inverter/gain-előjel következetes használata továbbra is fontos. **Státusz:** négy módosított source/test fájl és az új `FLOW-DIRECT-V2.md` nem része a HEAD commitnak. A jelentés ezt külön állapotként kezeli.

## 3. Controller- és RC-architektúra

### 3.1. Mi bizonyított, és mi nem?

**[K]** A firmware több alternatív inputbackendet tartalmaz. `Input::begin` választ receiver-eszközt a feature és a portbeállítások alapján; a PPM és ESP-NOW létezése nem jelenti, hogy sorba kötve működnek a repülésvezérlőn. `Device/InputPPM.*` és `Device/InputEspNow.*` két külön bemeneti út.

**[?]** Saját Xbox-kezelőprogram, RadioMaster-specifikus adófirmware és a tényleges adó-ESP32 teljes projektje nem került elő a vizsgált verziókezelt állományokból. A `docs/wireless.md` külső JR-bay ESP32 adóprojektre hivatkozik. Ez útmutató és lehetőség, nem az adott drón adóoldalának bizonyítéka. A rendelkezésre álló könyvtárban transmitter osztály van, de az nem azonos a felhasználó beépített adóprogramjával.

### 3.2. PPM

`InputPPM::begin` GPIO interruptot telepít a konfigurált élmódra. `handle()` két él között `micros()` különbséget mér. **3000 µs-nál hosszabb** intervallum a frame-szinkron; a további szélességek csatornaértékek. Már a negyedik csatorna után `_new_data=true`, a komment szerint a botok válaszidejének csökkentésére. `needAverage()` igaz; ez az inputfeldolgozás átlagoló útját aktiválhatja. A 3. fogadott csatorna induláskor 1000, a többi 1500. Ez AETR-jellegű kiinduló sorrenddel konzisztens, de nem igazolja egy konkrét rádió beállítását.

### 3.3. ESP-NOW

`InputEspNow` az `EspNowRcLink::Receiver` objektumot használja, és új csomagnál nyolc csatornát másol át; különben `INPUT_IDLE`. A receiver adapter maga nem állít elő periodikus új RC mintát, és nem kér átlagolást.

A helyileg telepített, PlatformIO által kért `espnow-rclink` v0.1.1 függőség `Protocol.h` fájljában:

| Elem | Kód/érték |
|---|---|
| RC adat | `RC_DATA=0x01` |
| alive / FC adat | `0x10` / `0x11` |
| párosítás kérés/válasz | `0xfe` / `0xff` |
| `MessageRc` | packed: type + 4×int16 botcsatorna + 4×int8 AUX + checksum = 14 bájt |
| checksum | XOR, induló érték `0x55` |
| bemeneti határok | 880…2120, közép 1500 |
| AUX felbontás | 5 µs-egyenértékű lépés, középhez képesti kódolás |
| Wi-Fi csatornatartomány / default | 1…13 / 7 |
| discovery / beacon / alive | 200 / 50 / 1000 ms |

Ezek **linkkezelési időzítések**, nem 20 Hz/1 Hz botfrissítési követelmények. Az RC update rate az adó csomagküldésétől és a feldolgozástól függ. A callback checksumot és engedélyezett MAC-et vizsgál. A lokális függőségben az általános 2…14 bájtos hosszellenőrzés nem különíti el teljes szigorral a RC_DATA teljes hosszát: rövidebb RC-payload lehetősége külön robusztussági auditot indokol, nem igazolt oka egy repülési hibának. A függőség nem verziókezelt saját forrás, ezért az elérési út és a kért verzió együtt azonosítja az itt olvasott megvalósítást.

### 3.4. Csatornafeldolgozás és failsafe

`Input::processInputs` megőrzi az `inputRaw` értéket, alkalmazza a csatornatérképet, közép-/végpont-korrekciót és a feldolgozott R/P/Y deadbandet. Az alap map yaw/throttle cserét tartalmaz: `input.channel[2].map=3`, `input.channel[3].map=2`. A kódban R/P/Y/T belső sorrend így nem egyezik szó szerint az AETR rádiócsatornasorrenddel.

A receiver failsafe első szintje 100 ms adatvesztés után lép be. A második szint `failsafe.delay`, 2…200 tizedmásodpercre korlátozott értéke alapján működik; default 4, azaz 400 ms. A failsafe nem a flow frissességével azonos időzítő. A csatornák default failsafe értéke botokra 1500, throttle-ra 1000; AUX-on hold lehet érvényben.

### 3.5. Deadband fejlődés

Az önálló yaw deadband javítása nem `MSP_RX_CONFIG` deadbandmezőt hozott létre. A tényleges parancsok: `MSP_RC_DEADBAND=125`, `MSP_SET_RC_DEADBAND=218`; a Stick Center a RX_CONFIG `midrc` útja maradt. Az olvasási payload 5 bájt: generic, yaw, nem támogatott altitude nulla, nem támogatott 3D throttle uint16 nulla. Rövid írás nem okoz részleges állapotváltozást. Generic a meglévő int8 miatt 0…127, yaw uint8 miatt 0…255.

Az `input_deadband` neve/defaultja 3 maradt. Új `input_yaw_deadband` defaultja 3; régi mentés migrálásakor a mentett generic értékből inicializálódik, hogy a korábbi viselkedést megőrizze. 1500-as középnél 15-ös yaw sáv esetén 1485 és 1515 is nulla; 1484/1516 már −1/+1 feldolgozott eltérés. A Receiver-tab raw 1488-at mutathat úgy, hogy a PID setpoint nulla. A smoothing átmeneti kifutását ez nem szünteti meg. `rcControlsConfig_t.deadband` és `.yaw_deadband` külön frissül a Blackbox bridge-ben.

## 4. ESP32/ESP32-S3 platform és buildrendszer

**[K]** A PlatformIO több targetet tart fenn: ESP32, ESP32-S2, ESP32-S3, ESP32-C3, ESP8266, RP2040. Ez támogatási készlet, nem bizonyítja mindegyik fizikai használatát. A kezdeti szenzor- és FLOW buildnaplók ESP32-t, a későbbiek S3-at igazolnak.

A klasszikus ESP32 út `lolin32`, 240 MHz, 80 MHz flash, `partitions_4M_nota.csv`, platform 6.10.0. A jelenlegi S3 út platform **6.5.0**, `boards/esp32s3_flash_16MB.json`, Arduino, 240 MHz CPU, 80 MHz QIO flash, `qio_opi` memory type, `default_16MB.csv`. Az alkalmazáspartíció mérete a build szerint **6 553 600 bájt**, nem a teljes 16 MB. A board JSON 16 MB fizikai flashbeállítása ezért nem mond ellent a kisebb firmware-határnak.

Az S3 build `VSPI=FSPI`, USB mode/CDC és core-hozzárendelő makrókat használ. Ezek kompatibilitási célbeállítások; nem alakítják át a PWM-et más backenddé. `EscDriverEsp32` marad az RMT megvalósítás.

A korai L3G4200D validáció dokumentált fordítási hibái: új Arduino/framework alatt meglévő RMT/GPIO és `SPI_FLASH_SEC_SIZE` inkompatibilitás. Ideiglenes kompatibilis platformfájllal 6.10.0 / Arduino-ESP32 2.0.17 mellett sikerült a build. Ez buildjavítás, nem szenzoradat-helyességi mérés.

Native oldalon a Windows ArduinoFake `Print`/`String` túlterhelések és mérettípusok akadályozták a teljes készletet. A célzott `test/imu.ini`, később `test/all_native.ini` és hostadapterek lehetővé tették a valódi production metódusok tesztelését. A deadband munkánál a `PIOTEST_RUNNING_NAME` kiválasztás, Unity include és packed-bitfield elrendezés javítása is része volt a harnessnek. Az adapteres teszt nem teljes MCU-periféria-emuláció.

A `fe36de3` S3 `build_identity.py` pre-scriptet tartalmazott; a `fdbd120` diff ezt eltávolítja. Ezért régebbi `source_id`-s buildidentitást nem szabad feltételezni a mai firmware-ről. A fordítási banner önmagában több, dirty állapotban fordított binárist nem különböztet meg megbízhatóan.

## 5. Kereskedelmi hardver visszafejtése

| Részegység | Repository-bizonyíték | Következtetés és határ |
|---|---|---|
| Gyro | L3G4200D driver, 0x69 / WHO_AM_I 0xD3 | Külön gyro; nincs beépített accel. Nem MPU-kompatibilis skála. |
| Accel | LSM303DLHC 0x19, kontrollregiszterek és mágneses családszignatúra | Külön gyorsulásmérő; a probe nem egyedi szilíciumazonosítás. |
| Mag | LSM303DLHC/HMC jellegű 0x1E H43 | Azonos cím/ID miatt a feliratból vagy probe-ból nem választható biztosan a megfelelő érzékenység. |
| Baro | BMP085/BMP180 0x77, ID 0x55 | Hőmérséklet-kompenzált nyomás; nem lefelé néző távolságszenzor. |
| FLOW | 14 bájtos UART frame, ismételt X/Y | A keretezés és előjeles mezők támogatottak; checksum, minőség és natív egység nem bizonyított. |
| IR panel | GPIO9, négy LOW impulzus csoportja | Megfigyelő obstacle-bitmask; fizikai irányslotok és távolság nem igazoltak. |
| Kameramodul | Nincs a jelenlegi forrásban igazolt képstream-driver | A FLOW csomag nem kameraképadat. Szenzortípust és képprotokollt nem lehet megadni. |
| Kameraszervó | Általános szervókimeneti kód van | Ebből nem bizonyítható külön kameradöntő hardver vagy használati történet. |
| Motorvezérlők | RMT PWM/OneShot auditok, konfiguráció és outputút | Egyedi paneljel-értelmezés; standard BLHeli-kompatibilitás nem igazolt. |
| Motor és propeller | Auditokban mechanikai kérdések és sérült/javított propeller említése | Dokumentált lehetséges zavaró tényező; nem mért ok-okozati bizonyíték. |
| Akkumulátor/panel | ADC-kód és felhasználói hardverfeltételezések egyes auditokban | Nincs teljes, bemért tápséma; a JSON boarddefiníció nem helyettesíti azt. |

Az eredeti panelen használt feszültségszintek többségére nincs hiteles végső kapcsolási rajz. Az IR dokumentáció kifejezetten külső szintillesztést feltételez. A jelvezeték-színek és az akkumulátorvédelem megkerülésének aktuális fizikai állapota a külön beszélgetési rekonstrukció és friss kapcsolási rajz tárgya; a kódból nem bizonyítható.

## 6. IMU- és szenzorintegráció

### 6.1. L3G4200D

`Device/GyroL3G4200D.h::begin`: I2C, default 0x69; `testConnection`: 0x0F regiszterből pontosan egy bájt, érték 0xD3. Inicializálás: 0x20=0x07 power-down, 0x21/22=0, 0x23=0xA0 (BDU, little-endian, ±2000 dps), 0x24=0, FIFO 0x2E=0, 0x30=0, majd 0x20=0xFF. Startup várakozás 250 ms csak inicializáláskor. `readGyro` hat bájt 0x28|0x80 címről, little-endian XYZ. `getGyroScale=0.070`, `getRate=800`; `setRate` és MPU-s DLPF átállítás itt nem konfigurálja át a szenzort.

A jelenlegi rollback utáni driver **nem tartalmazza** a `fe36de3` későbbi ZYXDA-ready vizsgálatát. A sikeres hatbájtos olvasás és a fizikailag új konverzió ezért nem azonos bizonyíték. Ezt fontos különválasztani a korábbi CONTROL_TIMING fogalmaitól.

### 6.2. LSM303DLHC accel

`AccelLSM303DLHC::begin`: kizárólag I2C/0x19; 0x20 végül 0x77, 400 Hz XYZ; 0x23=0x88, BDU, high-resolution, ±2 g; HPF és FIFO kikapcsolva, hogy a gravitációs komponens megmaradjon. A 0x28|0x80 burstből balra igazított, 12 bites ketteskomplementer érték keletkezik, explicit előjelkiterjesztéssel. Skála 0,001 g/count, majd a sensorút SI-gyorsulásra alakítja.

Probe: olvasható CTRL1 és 0x1E:0x0A…0x0C = 0x48,0x34,0x33. Ez H43 családszignatúra, nem egyedi accel WHO_AM_I. Az eszköz explicit accel-provider a `Hardware`/`ModelState` rétegben. DEFAULT accel alignment a dokumentált öröklési viselkedéssel kapcsolódik a gyro alignmenthez; a board alignment további transzformáció. Az upside-down szerelés és későbbi fizikai áthelyezés pontos története nincs dátumozottan rögzítve.

### 6.3. Mágneses szenzor

`MagLSM303DLHC`: 0x1E; 0x00=0x14, 0x01=0x20, 0x02=0x00; 30 Hz, folyamatos mérés. A 0x03 burst big-endian X/Z/Y sorrendű; a kód XYZ-re rendezi. X/Y osztó 1100, Z osztó 980, API-egység gauss. −4096 túlcsordulásjelző, nem mérési adat. HMC5883 és LSM közös H43-je miatt explicit eszközválasztás szükséges lehet.

A mag jelenléte nem bizonyít heading holdot. A `FLOW-MOTION-PHASE2.md` szerint az ott használt Mahony/Madgwick magága ki volt kapcsolva; a világkoordináta ezért AHRS-referencia, nem garantált észak/kelet. A yaw rate PID és a mágneses iránytartás nem ugyanaz.

### 6.4. Barométer és magasság

A BMP driver a kompenzált Pa értéket adja tovább, nem nyers ADC-t. Az OSS3 két konverziója elméletileg kb. 33,2 Hz maximumot jelent; a scheduler kerekítése és I2C overhead miatt a tényleges ráta alacsonyabb. A nyomás→relatív magasság külön szűrés és baseline után történik.

`HeightEstimator` helyi referencia esetén:

```text
h_raw = 44330 × (1 − (P/P0)^0.19029495)
a_world = rotate(q, a_body)
a_vertical = a_world.z − 9.80665
```

A baseline legalább 1,8 s és 40…64 álló, disarmed mintából; legfeljebb 6 Pa szórás és 2 Pa első/utolsó negyedátlag-különbség. 20%-os kétoldali csonkolt átlag, runtime-only referencia. Median-of-5 + tényleges baro-dt-jű PT1; alap cutoff 1,5 Hz. A kamera talajtól mért alapmagassága külön offset. A fused height nem terepkövető távolságmérés és nem magasságtartó gázszabályozó.

### 6.5. Út a szabályozóig és a visszavont frissességi réteg

Jelenleg `Hardware` választ drivert; `SensorManager`/`GyroSensor` és `AccelSensor` olvas, skáláz, igazít, kalibrál és szűr; a fusion attitude-et állít elő; `Controller` a gyro és attitude állapotból számol. Az ESP32-S3 producer/consumer eseménysorának részletei a 16. fejezetben szerepelnek.

A történeti `I2C-SENSOR-SAFETY.md` ennél erősebb állapotgépet dokumentál: gyro stale 25 ms, accel 100 ms, baro/mag 250 ms; armed fault-latch és disarm; nyugtázáshoz arm switch OFF és 500 ms egészséges gyro; I2C legfeljebb 230 µs clock-stretch és 2 ms tranzakcióhatár; recovery csak disarmed, legfeljebb három próbálkozás, legalább egy másodperc közzel. Ezeket **nem szabad a mai rollback utáni rendszer meglévő garanciáiként idézni**. Az archive és a diff azt is megőrzi, mely problémákra készültek.

## 7. Motorvezérlés fejlődése

### 7.1. Azonosítás és kiosztás

A `FLOW-HOLD-V2.md` és `HEIGHT-ESTIMATOR.md` dokumentált fizikai kiosztása:

| GUI-motor | Belső index | GPIO | Hely |
|---|---:|---:|---|
| M1 | 0 | 12 | jobb hátul |
| M2 | 1 | 13 | jobb elöl |
| M3 | 2 | 21 | bal hátul |
| M4 | 3 | 14 | bal elöl |

Ez a konfigurált, ellenőrzöttként dokumentált kiosztás, **nem az S3 compile-default**, amely 39/40/41/42. A `Mixer::begin` a betöltött `pin_output_i` értékeket csatolja a driverhez; nem egy második, fix 12/13/21/14 táblából dolgozik. A geometriai QUADX index és a GPIO-kiosztás külön réteg. A forgásirány és a propeller emelőiránya újabb, fizikai réteg; a motor helyes indexe azt nem bizonyítja.

### 7.2. Protokollok

Korábbi auditban az ONESHOT125, async=1, rate=2000 szerepelt. A driver számítása szerint 1000→125 µs, 1130→141,25 µs, 1500→187,5 µs, 2000→250 µs HIGH, 500 µs programozott periódussal. Ez nem 1000…2000 µs PWM.

Az október 6-i `PWM-416-AUDIT` szerint az eredeti szeptemberi méréshez az **async PWM 416 Hz** jelcsalád állt közelebb. A beállítás a meglévő PWM-kódot használta; nem LEDC/MCPWM implementáció került bele. `Model::sanitize` async PWM esetén 50…480 Hz-et enged, így 416 megmarad. A driver integer periódusa `1000000/416=2403 µs`. A 0,3 µs tick miatti programozott példák:

| Parancs | HIGH µs | LOW µs | Gap nélküli kitöltés |
|---:|---:|---:|---:|
| 1000 | 999,9 | 1403,1 | 41,610% |
| 1130 | 1129,8 | 1273,2 | 47,016% |
| 1500 | 1500,0 | 903,0 | 62,422% |
| 1920 | 1920,0 | 483,0 | 79,900% |
| 2000 | 2000,1 | 402,9 | 83,233% |

A valós periódushoz hozzáadódhat az ISR újraindítási késése. A szomszédos pulse-ok távolságának és jitterének elektromos mérése nélkül a 416 nem igazolt pontos kimeneti frekvencia. A standard BRUSHED mód megléte sem bizonyítja, hogy ezek a saját panelek azt várják.

### 7.3. Küszöbök és fizikai válasz

A történeti auditok 1130-as idle-t és 1000-es disarm commandot kezelnek. A 1130 nem compile-default: jelenleg az általános default 1070. A mechanikus indulási küszöb, ismételt felpörgés, akkufüggő leállás és terhelt reakció csak méréssel ítélhető meg; a forrás egy commandot ír, nem motorteljesítményt vagy fordulatot.

A tároló tartalmaz egy dátumozatlan `pyDrone_dump.txt` fájlt BRUSHED/480 és yawReverse=1 beállításokkal. Ez eltér a dokumentált újabb állapottól. Nem használható a 2026-10-11-i repülőgép aktuális EEPROM-jának bizonyítékaként, és nem rendelhető önkényesen augusztusi kísérlethez.

### 7.4. Disarm és dupla jel hipotézis

`Mixer::_stop()` disarmed állapotban igaz. `writeOutput()` ekkor `outputDisarmed[i]` értéket választ, nem a számolt PID-mixet. A szándékos MSP motorteszt ezt a disarmed értéket átírhatja; ilyen felülírás a software motorértékekben is megjelenik. A PID számolása disarm alatt nem egyenlő PID-parancs motorra engedésével.

A mentésben megőrzött `DISARM-MOTOR-AUDIT.md` M2/M4 indulási beszámolót és mind a négy `outputUs=1000` értéket dokumentál. Tíz teszt nem talált gate-bypasst vagy frontmotor-specifikus második írót. **A 1000-es PWM ugyanakkor elektromos jel, nem csend.** Az egyedi panelnek ezt stopként kell értelmeznie; a tényleges hullámforma és földreferencia bizonyítéka hiányzik. A mai kódban a korábban bevezetett atomikus pulse slot is visszaállt sima `int32_t`-re; ez külön szoftveres következetességi kérdés, nem bizonyított fizikai hibamagyarázat.

## 8. Mixer és motorallokáció – részletes összehasonlítás

### 8.1. Végrehajtott kód, nem Betaflight-név alapján feltételezett viselkedés

A lánc: `Controller::outerLoop` → `innerLoop` → `Control::Pid::update` → `state.output` → `Output::Mixer::updateMixer` → `writeOutput` → `EscDriverEsp32::write/apply` → RMT. A vendored Betaflight könyvtár többek között MSP-/Blackbox-kompatibilitási funkciókat szolgál ki; a Betaflight header `LEGACY`, `pidSumLimit` vagy thrust-linearization mezője önmagában nem jelenti az upstream Betaflight mixer végrehajtását.

### 8.2. Tengelyforrások és QUADX mátrix

A jelenlegi `Mixer.cpp` explicit konstansai:

```text
R = 1.25 × controller_roll_output
P = 1.15 × controller_pitch_output
Y = (yawReverse ? +1 : −1) × controller_yaw_output
T_requested = limitThrust(controller_throttle)
```

Ezek után a tengelyenkénti mix, még collective nélkül:

| Motor | Roll | Pitch | Yaw-forrás | Collective |
|---|---:|---:|---:|---:|
| M1 jobb hátul | −1 | +1 | −1 | +1 |
| M2 jobb elöl | −1 | −1 | +1 | +1 |
| M3 bal hátul | +1 | +1 | +1 | +1 |
| M4 bal elöl | +1 | −1 | −1 | +1 |

```text
c1 = −R + P − Y
c2 = −R − P + Y
c3 = +R + P + Y
c4 = +R − P − Y
```

A yaw-oszlop a **már előjeligazított Y-forrásra** vonatkozik. `yawReverse=0` mellett a nyers controller-yaw szerinti effektív oszlop ennek ellentettje. A GUI-motor 1-től, az array 0-tól indexel. A `QUADX_1234` más sorrendű beépített geometria; a dokumentált drónmapping a normál QUADX-ra szól.

### 8.3. Miért nem ±410 µs a Blackbox −410-es PID összege?

A Blackbox P/I/D/F mezői a belső tagok ezerszeresei, még a végső sum clamp és TPA előtt. Ha a tagösszeg −410, az **−0,410 normalizált** kérés, nem −410 µs. 1130…1920 esetén:

```text
midpoint = (1130+1920)/2 = 1525
half_range = (1920−1130)/2 = 395
PWM_i = round(1525 + 395 × clamp(T+c_i, −1,+1))
```

A korábbi, 1,00 rollskálájú esetben `0.410×395=161.95 µs`: ezért kb. ±162 µs a párkorrekció. A 1630/1615 és 1306/1292 példa magas/alacsony párátlaga 1622,5 és 1299,0; a közös közép 1460,75, félkülönbség 161,75. Ez numerikusan jól illik a −410 körüli régi skálázáshoz, kisebb további pitch/yaw komponensekkel. A 1420 körüli RC throttle nem feltétlenül ez a PWM-közép: a bemenetet normalizálás, motorvégpont-leképezés és esetleges collective-eltolás választja el tőle.

**A jelenlegi 1,25 rollszorzóval ugyanez, más korlát nélkül, kb. ±202,44 µs.** A régi ±162-es magyarázatot ezért nem szabad változatlanul a mai forrásra alkalmazni. TPA, sum limit, egyéb tengelyek és allocation-scale további eltérést okozhatnak. Ez számítási konzisztenciavizsgálat, nem a példa nyers CSV-sorának mostani újraelemzése.

### 8.4. Régi viselkedés

`mixer_attitude_priority=0` mellett a korábbi AIRMODE-blokk fut. AIRMODE nélkül T változatlan marad, és a végső motorok külön-külön klippelődnek. Ez a korlát közelében tönkreteheti a kívánt differenciált.

AIRMODE esetén `min/max` kezdetben nulla; `range=(max−min)/2`. Ha range>1, minden tengelymixet oszt range-dzsel és T=0. Egyébként `T=clamp(T,−1+range,1−range)`. Ez a fél-span szabály nem ugyanaz, mint az aktuális aszimmetrikus minimum/maximum alapján számított pontos megengedett collective-intervallum. A legacy globális saturation jel a nem-szervó output `>=0.98` esetéből származik; nem fizikailag mért nyomatékhiány.

### 8.5. Új allokátor

Csak bekapcsolt `mixer_attitude_priority`, beépített QUADX/QUADX_1234, pontosan négy motor és szervómentes konfiguráció esetén aktív. Minden más geometria a legacy ágon marad.

```text
L = −1
U = (0 < motorLimit < 100) ? 2×motorLimit/100 − 1 : 1
c_min = min(c_i); c_max = max(c_i)
span = c_max − c_min
s = span > U−L ? (U−L)/span : 1
c'_i = s × c_i
T_final = clamp(T_requested, L−min(c'_i), U−max(c'_i))
u_i = T_final + c'_i
```

Az eltolás minden motorra azonos, ezért nem módosítja a differenciált, amíg s=1. Ha a teljes kért span meghaladja a rendelkezésre álló tartományt, minden tengely korrekciója közös faktorral csökken. Ez nem tengelyenként külön prioritást osztó optimalizáló; a névben szereplő attitude priority a collective-vel szembeni elsőbbséget jelenti.

1130…1920 mellett a rendelkezésre álló teljes span 790 µs. A dokumentált 2120/1450 kérés −200 µs collective shift után 1920/1250 lehet: a 670 µs különbség megmarad. A 790 µs-nál nagyobb span már közös skálázást igényel. A szűkített motor-output-limit U-t is csökkenti, így az allokátor ezt előre figyelembe veszi.

### 8.6. Szimmetria, telítés és integrátor

Tiszta roll vagy pitch esetén a kiinduló tengelymix +X/−X szimmetrikus. Egy közös collective-eltolás után az eredeti pilótathrottle-hoz képesti növelés és csökkentés már nem szükségképpen szimmetrikus, miközben a motorpár-differenciál megmarad. Több tengely együtt eleve aszimmetrikus extrémumokat adhat.

Az új ág `outputSaturated=true` értéke csak `s<1`: tehát valódi, számított korrekcióspan-vesztés. Pusztán egy motor végpontra érkezése nem állítja be. A `Model::setOutputSaturated` ezt a következő PID-ciklusok felé globálisan továbbítja. A mai `Pid::update` telítéskor teljes I-fagyasztást végez; a történeti leépülést engedő október 4-i javítás nem maradt meg. Ez nem tengelyenkénti, visszaszámított anti-windup.

### 8.7. Authority korlátok és hangolóparaméterek

`Model::begin` a belső PID output-limitet ±0,66-ra állítja. Az I külön limitet kap (`pid_iterm_limit` százalékos normalizált átszámítással). A TPA a clamp utáni teljes kimenetet szorozza. Ezután jön 1,25/1,15, mix, allocation és PWM-végpont. A header `pidSumLimit=660` ehhez kapcsolódó kompatibilitási érték; nem közvetlen ±660 µs fizikai motorlimit.

Tiszta rollnál TPA=1, teljes ±0,66 PID, 1,25 skála és 395 µs félrange mellett kb. ±325,875 µs, azaz 651,75 µs párkülönbség kérhető, mielőtt más korlátot figyelembe vennénk. Ez nem bizonyítja, hogy az adott motor ezt tolóerőben képes előállítani. P/I növelése csak addig növelheti a tényleges software differenciált, amíg a PID/allocation/output korlátok és a működési pont engedik.

Nincs runtime `mixer_roll_scale`/`mixer_pitch_scale` a jelenlegi kódban: a két szorzó constexpr. Van `mixer_attitude_priority` és `mixer_output_limit`, de az utóbbi felső motorkorlát, nem önálló lineáris korrekciógain. Nincs a végrehajtott mixerben igazolt thrust-linearization transzformáció. A Betaflight compatibility mező jelenléte nem ilyen funkció.

### 8.8. A/B és tárolás

Schema9 négy bájtot appendel a schema8 után; default `mixerAttitudePriority=true`. CLI `mixer_attitude_priority=0/1`, normál save/load. A kikapcsolás nem vonja vissza az 1,25/1,15 source-scale-t, sem a többi PID-konfigurációt. Az A/B teszt ezért az allokációs stratégiát hasonlítja össze, nem a teljes szeptemberi firmware-t állítja vissza. A disarm/MOTOR_STOP mindkét ágon a `writeOutput` szintjén felülírja a számolt értékeket.

## 9. Tápellátás és akkumulátor

A forrásból az ADC-feldolgozás és a konfiguráció bizonyítható, a fizikai nagyáramú hálózat nem. Az S3 target feszültség-ADC-je GPIO1, áram-ADC-je GPIO4; `ESPFC_ADC_SCALE=3.3/4096`. A `VoltageSensor` feszültségútja:

```text
V = filtered(ADC × ESPFC_ADC_SCALE)
V *= vbatScale × 0.1 × vbatResMult / vbatResDiv
```

Default: `vbatSource=0`, scale100, resDiv10, resMult1, cell-warning350. A feszültségút csak kiválasztott ADC-forrással fut. A kódban szereplő történeti Wemos-ellenállásosztó komment nem az S3/T-Energy panel hiteles ellenálláshálózata. A cellaszám becslése és a kijelzett feszültség helyessége fizikai kalibrációt igényel.

**[?]** A board JSON általános S3/16MB cél; nem tartalmaz LILYGO T-Energy-S3 kapcsolási rajzot, védett VBAT-netneveket vagy motoráram-útvonalat. Nem állapítható meg belőle, hogy a motorok a védelmen keresztül vagy azt megkerülve kapnak tápot, hol találkozik a motor-GND és az ESP-GND, illetve az USB jelenléte melyik ágat tartja életben.

A PWM jel értelmezésének referenciaföldre van szüksége; a firmware motorparancsának változatlansága nem zárja ki a referenciaföld vagy táp változását. Ez mérnöki összefüggés, nem a jelen gép kimért hibája. A második vizsgálati körhöz netenkénti rajz, terhelt feszültségmérés és vezeték/padazonosítás kell, nem csak ohmmérőn mutatott kerekített nulla.

## 10. Optikai FLOW visszafejtése

### 10.1. Port és tulajdonlás

`SERIAL_FUNCTION_FLOW_UART=1<<17=131072`. A serial konfiguráció normál baud- és pinmezőit használja; nincs hardcoded külön FLOW GPIO. Baud0 esetén fallback115200. Csak hardveres UART, konfigurált RX, kizárólagos funkciómask és egy aktív FLOW port fogadható el; megosztott MSP/RX/FLOW port elutasítható. TX-t a flow HAL −1-re állítja, a modulnak nem küld parancsot. A dokumentált S3 felállás UART1 RX7, TX−1, 115200. A korai GPIO32 példa **klasszikus ESP32 feltételes példa**, nem a mai S3 bekötése.

MSPv1 serial config 16 bites funkciómaskja nem képes a bit17-re; MSPv2 32 bites maskkal rendelkezik. A GUI Ports-tab mentésével elvesző helyi funkcióbit ezért valós konfigurációs kockázat, nem a parser hibája. `serial_index=-1`, nulla frame és rate0 esetén először a portadmissziót és a tényleges RX-konfigurációt kell vizsgálni. A repository nem őrzi minden ilyen egyedi hibás CLI-session teljes transzkriptjét.

### 10.2. Csomag

| Offset | Hossz | Értelmezés |
|---:|---:|---|
| 0 | 1 | 0x77 |
| 1 | 1 | 0x0E, kötelező signature, nem bizonyított általános length field |
| 2 | 2 | raw X, signed little-endian |
| 4 | 2 | raw Y, signed little-endian |
| 6 | 1 | ismeretlen field6 |
| 7 | 2 | repeat X, signed little-endian |
| 9 | 2 | repeat Y, signed little-endian |
| 11 | 1 | ismeretlen field11 |
| 12 | 1 | ismeretlen field12 |
| 13 | 1 | 0x99 footer |

Az ismételt és raw párok eltérése számlált esemény, nem automatikus elutasítás. A négy korai példacsomag azonossága nem bizonyít protokollkövetelményt. Field6/12 összefüggése vizsgálható, de a kód nem nevezi azokat minőségnek vagy checksumnak.

### 10.3. Parser és idő

`FlowUart` legfeljebb 64 bájtot olvas látogatásonként. Hibás header/footer után átfedő 77 0E vagy magányos 77 prefixet képes megőrizni; a payloadon belüli 77 nem kezdi újra automatikusan a valid frame-et. Részleges frame timeout100 ms; utolsó teljes minta stale250 ms. Ezek implementációs határok, nem kimért modul-specifikációk. A frame rate tényleges elfogadott frame-számlálás, nem beégetett 25.

Host-dekódolási időbélyeg áll rendelkezésre, nem a kamera expozíciós ideje. Pufferelt burstből érkező frame-ek rövid host-dt-je nem feltétlen szenzormintaköz. Emiatt a későbbi becslési/kalibrációs út izolált és időzítésileg megbízható frame-eket követel.

A mai, nem commitolt javítás külön mérnöki eredmény: hibás header/footer vagy frame-timeout az előző mintát rögtön érvényteleníti. Előtte a régi minta még a stale-határig valid maradhatott. A helyreállás a következő elfogadott frame. Ez a parser állapotváltozása; a controller csak a következő mailbox-megfigyeléskor reagál rá.

### 10.4. Mérési eszközök és kalibráció

`flow_debug` raw/repeat mezőket, életkort, portot és számlálókat közöl. `flow_reset` csak diagnosztikai ablakot nulláz, nem UART-ot, konfigurációt vagy PID-et. 64 bites összegek tesztelik a hosszabb gyűjtést; az átlag/szórás nem méter. A csomagablakok, timed stream és capture a nyomtatás miatti mintavétel-zavarást próbálják csökkenteni.

Startup zero: 1,5 s várakozás, 100 különálló friss frame, 25 Hz-nél kb. 4 s gyűjtés, Welford átlag/szórás, legfeljebb100 raw-count szórás, 8 s attempt timeout, 1 s retry. Ez szoftveres állójel-heurisztika, nem szenzorgyártói minőségi küszöb. A bias és a valid flag RAM-only; reboot után új mérés. A tartós gain/mapping és a runtime bias ezért két külön fogalom.

## 11. FLOW-alapú szabályozási verziók

### 11.1. V1 és V2 DIRECT

V1 egy tengely: X→roll. V2 két független source-szűrővel és disarmed preview-szűrővel bővítette; alap mapping X→roll/Y→pitch, opcionális swap/invert. A deadband a szűrő előtt van, és ez a sorrend a legújabb munkában is megmaradt:

```text
x_c = raw_x − bias_x
x_s = invert_x ? −x_c : x_c
x_d = sign(x_s) × max(|x_s|−deadband_x,0)
alpha = dt / (dt + 1/(2π f_lpf))
x_f += alpha × (x_d−x_f)
delta_angle = clamp(kp_x × x_f, −destination_limit, +destination_limit)
```

Y-ra azonos algoritmus saját állapottal. A gain fok/raw-count, nem m/s-erősítés. Friss sequence esetén lép a szűrő, nem minden PID-iterációban. Swap esetén gain/deadband/filter a source-hoz, limit és pilot override a céltengelyhez tartozik. A controller a pilóta szögcéljához adja a radiánra alakított offsetet, az outer PID **előtt**.

Alap: enable0, kpX/Y0, deadband0, LPF3 Hz, maxRoll/Pitch1°, stick deadband0,05, timeout120 ms. A legújabb változat a gain `[-1,+1]` véges tartományát engedi; korábban a negatív gain nem volt megengedett. Nincs új EEPROM mező ehhez.

Live kapuk: enabled, armed, ANGLE, érvényes RX/failsafe-mentesség, throttle minCheck fölött, kész biascal, flow valid és age<timeout, véges attitude, friss IMU/serial heartbeat (<50 ms). AIRMODE önmagában nem attitude mód. DIRECT nem követel magasságot vagy airborne gate-et és nem végez forgáskompenzációt. Pilot override csak az érintett céltengelyt nullázza; visszatéréskor új mintával priming, nem a régi offset visszakapcsolása történik.

### 11.2. Diagnosztikai sebességmodell és az előjelek korrekciója

A phase2 dokumentum ma is tartalmazza a korai, később felülírt előjelhipotézist. A velocity dokumentáció fejlécben kifejezetten jelzi az újabb megfigyelést: raw +X=bal, +Y=előre. Ezért a régi és új dokumentum egy mondatból kivágott képletei nem kombinálhatók tetszőlegesen. A végső beállításnak a sensor source-invert/swap és a body convention együttesét kell tükröznie.

A count/frame értelmezés továbbra is modellfeltevés. Ha a modul eleve sebességet adna, a dt-vel osztás hibás lenne. A hossz-, magasság- és sebességfüggő kontrollált eltolások éppen ezt hivatottak ellenőrizni; az alap scale0 az ismeretlen kalibrációt jelzi.

### 11.3. VELOCITY_PI

Új, kiválasztható út, nem a DIRECT átnevezése. A gyroablak integrálja a roll/pitch forgást a FLOW intervallum alatt. A 2×2 mátrix számlálóegység/radián tagjai:

```text
rotX = k_x_roll × deltaRoll + k_x_pitch × deltaPitch
rotY = k_y_roll × deltaRoll + k_y_pitch × deltaPitch
translation = corrected_raw − rotational_component
velocity ∝ mapped_translation × calibrated_scale × height / frame_dt
```

Ezután source mapping/előjel, velocity LPF és érvényességi feltételek. A PI tengelyenként friss sequence-re frissít:

```text
e = −velocity
P = kp × e
I_candidate = clamp(I + ki × e × dt, −iLimit,+iLimit)
```

Az output-limitet tovább növelő I-lépést elutasítja; egyébként átveszi a candidate-et, végül `P+I` szögkorlátozott. dt a kódban 5…120 ms; ki0 esetén I is nullázódik. Ez a FLOW PI anti-windup külön implementáció a belső rate PID globális saturation fagyasztásától.

Default: PI gain0, iLimit0,25°, maxRoll/Pitch1°, scale0, rotEnable0, magasságtartomány0,1…3 m, velocity LPF3 Hz, maxSpeed2 m/s. A kalibrációs és forgási mátrix nem automatikusan kitalált. A preview nem vezérli a motort, és a capture nem alkalmaz magától új paramétert.

### 11.4. Magasság és aktiválás

A jelenlegi VELOCITY_PI út relatív magasság-/airborne-feltételeket használ: alap aktiválás0,12 m, deaktiválás0,08 m, dwell350 ms. A mért kameratalp-offset külön hozzáadandó geometriai adat. Kézi magasság-override segít a padmérésben, de nem bizonyít felszállást.

A történeti október 2-i AIRMODE-bypass, az október 3-i cache-persistence és yaw-guard új paraméterei külön, részben visszavont korszak. Az akkori yaw-rejection18/tilt19 és `flow_vel_yaw_max_dps` dokumentáció nem garantálja ugyanazt a mai `FlowVelocity.h`-ban. A schema-migráció szándékosan nem támasztja fel a rollback során elhagyott FLOW mezőket.

### 11.5. Perzisztencia fejlődése

V2 beállításokhoz append-only blokk, velocityhez schema3/84 bájtos blokk, heighthez schema4 készült. Runtime bias, szűrőállapot, capture és integrátor nem mentett adat. Az RC deadband schema8-cal elkerülte a közben visszavont 5–7 számok újrafelhasználását. A mixer A/B schema9. Az elfogadott migrációk pontos régi méretet és azonos target-layoutot követelnek; nem általános ESP32↔S3 bináris konfigkonverterek.

## 12. PID és stabilizálás

`Pid::begin` jelenleg `dt=1/rate`. P a szűrt arányos hibából, I a relaxált hiba integráljából, D a mérés negatív deriváltjából, F a setpoint deriváltjából áll:

```text
e = desiredRate − gyroRate
P = filter(Kp × pScale × e)
I += Ki × iScale × relaxed_error × dt   [csak ha nincs saturation]
D = filters(Kd × dScale × (previousGyro−gyro) × rate)
F = filter(Kf × fScale × (setpoint−previousSetpoint) × rate)
u = clamp(P+I+D+F, −oLimit,+oLimit)
```

A PID bemenete radián alapú, a GUI számok és a belső K-k közötti átszámítás a Modelben történik. A D nem közvetlen szögsebesség-csillapítás: állandó gyro rate-nél a nyers D nulla, P viszont a rate hibára továbbra is reagál. ANGLE-ben roll/pitch outer attitude PID adja a desired rate-et; yaw továbbra is a stickből származó rate-setpoint. Ez nem yaw-heading hold.

A jelenlegi általános default P/I/D/F: roll42/85/24/72, pitch46/90/26/76, yaw45/90/0/72, level45/0/0/0. I-limit30, relaxRP/15 Hz, low-throttle I-zero engedélyezve, TPA10%/1650. Ezek nem a repült gép automatikusan kiolvasott értékei. A korábbi flight review-k level5 és level10 lassú külső gainjét, valamint több I-domináns fordulási pillanatot rögzítenek; teljes dátumozott tune-sorozat nem áll rendelkezésre.

Disarm alatt `resetIterm()` minden update előtt nullázza a belső/külső integrátorokat. Az utána lefutó update egy új kis I-lépést tehet bele, így egy nem nulla disarmed logérték nem bizonyít több cikluson át tartó akkumulációt. AIRMODE aktív állapotban a low-throttle nullázás szándékosan nem feltétlen fut; a földön épülő I kérdése ezért külön mérési probléma.

A `fe36de3` korszak tényleges sample-dt-t használt, 25 ms-tól és első/érvénytelen lépésnél nominal fallbackkel. A fusion Mahony/Madgwick útja is kapott új accel-sequence/dt kezelést. A rollback visszavonta ezeket. Így a régi `GYRO_SAMPLE_ELAPSED_NOMINAL_FIRST_OR_INVALID` CLI-kimenet nem írja le automatikusan a mai PID-et.

A forrásban ANGLE a roll/pitch F skáláját nullázza. Egy teljes módváltási auditnak ellenőriznie kell a rate módra visszatérés és az aktuátor/scaler általi visszaállítás teljes ciklusát is; önmagában egy kódrészletből nem állítunk új repülési gyökérokot.

## 13. Tesztelési módszerek és korlátaik

| Módszer | Mit vizsgált? | Mit nem bizonyít? |
|---|---|---|
| Native driver teszt, fake I2C | Regisztersorrend, endianness, hosszhibák, számítás | Valós busz rise time, zaj, tápstabilitás |
| Valódi Controller/Mixer hostadapter | Előjelek, kapuk, clamp, disarm felülírás | RMT periféria, thrust, légáramlás |
| Propeller nélküli motorvizsgálat | Csatornaazonosítás, indulás/stop, üresjárati viselkedés | Terhelt motor és propeller dinamikája |
| Kézi FLOW eltolás/forgatás | Bias, előjel, keresztcsatolás, timing | Automatikusan kalibrált m/s vagy stabil repülés |
| Ismert magasságú padmérés | H-skálázási feltevés és repeatability | Változó terep és propwash |
| Egytengelyes rögzített vizsgálat | Egy szabályozási tengely követése | Szabad repülés: csapágysúrlódás, pivot és tehetetlenség eltérhet |
| Blackbox repülési review | RC→setpoint→gyro→PID→motor parancslánc | Pontos liftoff/impact vagy thrust, ha nincs szinkron videó/mérés |
| Nyomás/IMU fixture replay | Ugyanazon bemenet külön algoritmuson | Módosított controller zárt hurkú repülése |
| Oscilloscope/logic capture javaslat | Pulse width, period, jitter, csatornakülönbség | Mechanikai késleltetés külön RPM/thrust jel nélkül |

Az egytengelyes rig végleges mechanikai terve és kalibrált súrlódása nem szerepel a repositoryban. A `MOTOR-ALLOCATION.md` rögzített riges A/B eljárást javasol, de ez nem kész tesztállvány-validáció. Ugyanazon akkumulátorállapot, mixer scale, PID, AIRMODE és motorvégpont tartása azért fontos, mert különben nem az allokátor az egyetlen megváltozott tényező.

A 20261003 flight review 87 CSV-t és 313 556 sort vizsgált; 86 egyedi tartalom, egy duplikált fájl. A „motor>1100” ott aktivitásproxy, nem felszállásdetektor. Ez explicit korrekciója annak a félrevezető feltételezésnek, hogy minden magas motorparancsú sor repülés közbeni thrustmérés lenne.

## 14. Blackbox és diagnosztikai infrastruktúra

### 14.1. Standard út és korlátok

Standard időbélyeg, RC, setpoint, gyro, P/I/D/F, motorparancs és engedélyezett szenzormezők használhatók. A motorok commandértékek. A PID tagok ×1000, clamp/TPA előtti értékek; a végrehajtott mixer diffjét ezekből csak a teljes transzformációval lehet rekonstruálni.

A FLOW logging saját controller-oldali snapshotot használ. A mixer debug más ütemezési ponton készülhet; nem minden sor minden mezőjének garantáltan ugyanaz az iterációs eredete. A nyolc debugcsatorna egyetlen kiválasztott mappinget visz, nem az összes diagnosztikát egyszerre.

A serial Blackboxhoz 4096 bájtos gyűrűbuffer, legfeljebb64 bájtos pumpálás és UART-kapacitásellenőrzés van dokumentálva; overflow dobott bájt, nem várakozó control loop. A raw flash backend neve ellenére szinkron flashírást végezhet. A történeti 2048/1024 bájtos batching javítást külön kell kezelni a jelenlegi rollback állapottól. A névleges lográta nem bizonyít hiánytalan logot: dropcounter és dekódolhatóság is kell.

### 14.2. Mai FLOW debug63…68

Az alábbi sorrend minden sorban `debug[0]…debug[7]`, a `Blackbox/FlowLog.h::fill/mapping` szerint.

| Mód | ID | Pontos mezősorrend |
|---|---:|---|
| FLOW_PITCH | 63 | source raw count; bias count; rotational count; longitudinal m/s×1000; pitch correction °×1000; base pitch °×100; measured pitch °×100; flags/age |
| FLOW_LATERAL | 64 | source raw count; bias count; rotational count; lateral m/s×1000; roll correction °×1000; base roll °×100; measured roll °×100; flags/age |
| FLOW_PI | 65 | rollP, rollI, pitchP, pitchI °×1000; actual roll output×1000; actual pitch output×1000; roll flags/age; pitch flags/age |
| FLOW_HEIGHT | 66 | height m×100; FLOW dt s×10000; raw lateral m/s×1000; raw longitudinal m/s×1000; source enum; gyro dt s×10000; gyro timing valid; pitch flags/age |
| FLOW_ROTATION | 67 | rawX; rawY; correctedX; correctedY; deltaRoll rad×10000; deltaPitch rad×10000; FLOW dt s×10000; pitch flags/age |
| HEIGHT_ESTIMATOR | 68 | raw height m×1000; filtered height m×1000; fused height m×1000; vertical velocity m/s×1000; filtered vertical acceleration m/s²×1000; source/validity flags; longitudinal m/s×1000; pitch correction °×1000 |

FLOW flags/age: uint16-ként értelmezve felső byte age_ms, 255-re telítve. Alsó bit0 flowValid, 1 calibrated, 2 velocityValid, 3 rotationValid, 4 heightValid, 5 adott tengely active, 6 korrekció limitált, 7 pilot override. Negatív int16-megjelenítés nem negatív életkort jelent. HEIGHT_ESTIMATOR debug5: source a legalsó biteken, valid<<2, baroValid<<3, airborne<<4, armed<<5. Source0 invalid,1 override a velocitynél,2 fused,3 baro fallback a megfelelő struktúrában.

### 14.3. MOTOR_ALLOCATION69

| Index | Jel | Skála |
|---:|---|---|
| 0 | requested collective throttle-limit után | normalizált×1000 |
| 1 | final collective | normalizált×1000 |
| 2 | kért correction span, scaling előtt | normalizált×1000 |
| 3 | correction scale | ×1000, 1000=megtartott |
| 4 | final−requested collective | normalizált×1000 |
| 5 | lower bound | normalizált×1000 |
| 6 | motorlimitet tartalmazó upper bound | normalizált×1000 |
| 7 | bitmask | integer |

Bit0 allocation applied; bit1 authority lost/saturated; bit2 csak shift; bit3 alsó végpont; bit4 felső végpont; bit5 armed; bit6 új quad allocator active. Legacy esetben debug2/3 nulla és **nem érvényes span/scale**, bit1 pedig a régi >=0,98 teszt, nem az új authority-vesztés jelentése. A debug disarmed állapotban is a számolt allokációt írhatja, miközben motor[] a végső disarm-felülírást tükrözi.

### 14.4. Történeti debugok: számazonosság nem jelent szemantikai azonosságot

A `fe36de3` állapotban I2C_HEALTH69, FLOW_TIMING70, PITCH_AUTHORITY71, FLOW_ROLL72, CONTROL_TIMING73 szerepelt. A rollback utáni mai69 MOTOR_ALLOCATION. Ezért **a log buildjének ismerete nélkül a 69-es debug nem értelmezhető**. A mostani ág append-only rendje nem őrzi automatikusan a visszavont ág összes ID-jét.

FLOW_ROLL72 régi mapping: eligible lateral m/s×1000; actual roll offset °×1000; base/final/measured roll °×100; incoming rejection; cache age ms32767-ig; flags. CONTROL_TIMING a loop/fresh gyro/PID/motor software időköz és fresh/reuse információ mérésére készült. Az archivált `CONTROL-TIMING.md` adja az akkori pontos nyolcmezős leképezést; a mai firmware-ben ez a mód nincs bizonyítva elérhetőként. A teljes történeti mappinget a változatlan dokumentumarchívum őrzi.

A CONTROL_TIMING73 pontos történeti mezői:

| Index | Jelentés |
|---:|---|
| 0 | Controller::update belépések közötti idő, µs |
| 1 | Új szűrt gyro publikációk befejezése közti idő, µs |
| 2 | A tényleges PID-ágig eljutó controller-hívások kezdete közti idő, µs |
| 3 | Motor driver apply befejezések közti idő, µs |
| 4 | bit0 fresh gyro; bit1 nincs fresh gyro; bit2 PID futott; bit3/4/5/6 loop/gyro/PID/motor intervallum már mérhető |
| 5 | Friss gyro nélküli controller-hívások aktuális egymást követő száma |
| 6 | Ennek boot óta mért maximuma |
| 7 | Controller-hívások száma modulo32768 |

Az időértékek32767-re telítettek. A PID-időköz nem a PID számításának futásideje; a gyro időpont szoftveres érkezés, nem ADC-expozíció; a motor apply nem pulse repetition. Elmaradó eseménynél az utolsó dt marad, nem keletkezik új mérés. A CLI min/max/átlag és számlálók boot óta kumulatívak; a régi maximum változatlansága nem újabb hiba bizonyítéka. A mailbox `snapshot_age_us` a telemetria korát is megmutatja.

## 15. Kudarcok, félrevezető feltételezések és visszavont utak

| Feltételezés/út | Kísérlet vagy bizonyíték | Ténylegesen megállapítható ok/korrekció | Tanulság |
|---|---|---|---|
| MPU-skála jó minden gyróra | L3G driver teszt | Saját0,070 dps/LSB kell | Az API közös, az érzékenység nem. |
| Gyrohoz mindig accel tartozik | L3G hasAccel=false | Külön AccelDevice | Hardverfunkciót nem szabad szintetikus nullával pótolni. |
| H43 egyértelmű szenzorazonosító | LSM/HMC driver | Megosztott signature | Explicit típus és helyes Z-skála szükséges. |
| Újabb platform automatikusan kompatibilis | Korai build failure | RMT/EspWire/flash API-ütközés | A függőségverzió mérnöki állapot része. |
| Célzott teszt siker = teljes suite siker | Windows native buildhiba | Célzott és teljes futás elkülönítve | A 92/92 scope nélkül félreérthető. |
| FLOW footer jó → fizikailag jó adat | Parser modell | Nincs igazolt checksum/quality | Framing-valid ≠ motion-valid. |
| Raw FLOW előjele már végleges | Phase2 és újabb velocity dokumentum | Korai előjelfeltételezés felülírva | Fizikai tengelyteszt nélkül nincs biztos negatív visszacsatolás. |
| Relatív baroheight = kamera–padló távolság | Height dokumentáció/replay | Külön camera offset, drift/noise | A magasságmodell korlátja a velocity skálát is érinti. |
| AIRMODE = ANGLE/FLOW hold | Flight review és modekapuk | AIRMODE nem szögszabályozó | Módkapcsoló és tényleges gate külön vizsgálandó. |
| Névleges800 Hz = tényleges800 Hz | CONTROL_TIMING és fix | Mért sample-dt eltérhetett | Configfreq nem futásidejű mérés. |
| Változatlan gyroadat új mintát jelent | I2C-safety audit | Frissességi/szekvencia-gate kellett | Megtartott adatot ne integráljunk automatikusan újként. |
| Globális saturationkor teljes I-freeze mindig jó | ITERM-RECOVERY | Ellentétes hiba sem tudta leépíteni I-t | Anti-windup és unwind nem azonos. Javítás később rollbackelve. |
| Atomic slot mind a négy motort szinkronizálja | RMT audit | Csak csatornánkénti adatátadás | Többcsatornás fáziszárás nem következik belőle. |
| A motor forgása igazolja a protokollt | OneShot/PWM416 összevetés | Jelcsaládok jelentősen eltérnek | A saját panel értelmezését mérni kell. |
| Disarmed1000 = nincs impulzus | Encoder teszt | PWM pulse továbbra is van | Stop parancs és elektromos csend különbözik. |
| M2/M4 indulás bizonyít pitch-bypasst | Disarm audit | Nem találtak software bypass-t | A jelenség valódisága és a feltételezett oka külön állítás. |
| PID−410 = −410 µs | Mixer számítás | Ezerszeres normált logegység | Egységtranszformáció nélkül téves authority-következtetés. |
| Végpont érintése mindig elveszett torque-kérés | Új allocator | Shift megőrizheti a differenciált | Span-scale jobb software authority jelző. |
| A rollback csak FLOW-t változtatott | fe36→fdb diff | dt, safety, ISR, atomic út is visszavonva | Teljes diffet kell értékelni, nem feladatnevet. |
| Okt8 HEAD már minden legújabb változás | dirty diff | DIRECT fix külön munkapéldány | HEAD, build és installed firmware három külön állapot. |

Nem igazolt „tényleges ok”: az indoor yaw-pörgés egyetlen kiváltója, az egyik oldal rossz emelése, a motorvezérlő deadtime-ja, a javított propeller dinamikája vagy a tápág szakadása. A repository ezekre nem ad kontrollált kizáró tesztet. A jelentés ezért nem alakítja a lehetséges magyarázatokat utólagos biztos diagnózissá.

## 16. Jelenlegi architektúra

```text
Pilóta / adó fizikai megvalósítása [repositoryból nem teljesen azonosított]
       │
       ├─ konfigurált soros RX
       ├─ PPM GPIO + interrupt
       └─ ESP-NOW + espnow-rclink            [alternatív bemenetek]
                         │
                  Input: raw → map → center/range → deadband → smoothing/rates
                         │
                      RC állapot / failsafe / módok
                         │
I2C gyro ─→ GyroSensor ─→ filtered gyro ─────────────────────┐
I2C accel → AccelSensor → Fusion → attitude ─────────────┐   │
                                                       ↓   ↓
FLOW RX UART → parser → bias / DIRECT vagy velocity ─→ Controller
                    ↑                    │          ANGLE outer PID
baro → relative HeightEstimator ──────────┘          roll/pitch/yaw rate PID
                    ↑                              clamp → TPA
                    IMU                                      │
                                                            ↓
IR GPIO9 → edge ring → decoder → diagnostics       Mixer source scales
   [nincs vezérlési bekötés]                         QUADX / allocator vagy legacy
                                                            │
                                           disarm/MOTOR_STOP/test override
                                                            │
                                               EscDriverEsp32 → RMT
                                                            │
                                            4 saját motorvezérlő → motor/propeller

Controller/estimator/mixer snapshots → CLI/stream/Blackbox
Táp és közös referencia: fizikai rajzzal külön igazolandó; ADC csak megfigyelés.
```

S3 scheduler: timerből ébresztett `gyroTask` core1/priority24/8192 stack; `pidTask` core0/priority1/8192 stack. A producer `Espfc::update(true)` szenzort olvas, input/actuator/serial/buzzer feladatot is végez. A consumer `updateOther()` a queue-ból egy eseményt vesz: gyro esetben `preLoop→Controller→esetleges Mixer/Blackbox→postLoop`, accel esetben fusion. `_loop_next` fél névleges ciklusos kapuja miatt a mixer/Blackbox nem szükségképpen minden controller-híváskor fut. Az esemény nem önálló teljes, időbélyegzett szenzormintacsomag.

A current `gyroTimerIsr` lokális `xHigherPriorityTaskWoken` változója nincs explicit pdFALSE-ra inicializálva; a történeti fix diffje megmutatja a visszavonást. Ez konkrét további auditpont. A forrásvizsgálat nem bizonyítja, hogy ez az adott repülésben hibát okozott.

A sensorok, a FLOW frame-ek, a PID-hívások és az async motorimpulzusok nem közös hardveróra által fáziszárt folyamatok. A külön frekvencia önmagában nem hiba; a minták időzítési szerződése, frissessége és a tényleges késleltetés az ellenőrizendő. A mai állapot nem nevezhető az október 4-i összes timing-fixet tartalmazó rendszernek.

## 17. Aktuális konfigurációs táblázatok

**Jelölés:** A = forrásbeli compile/constructor default; P = tartósan konfigurálható; D = korábbi dokumentált beállítás, nem friss EEPROM-kiolvasás; R = runtime-only; T = teszt/példa. A jelentés nem nyitott soros portot, ezért „ma a gépen aktív” értéket nem állít.

| Beállítás | Érték | Típus és forrás |
|---|---|---|
| CPU / flash clock | 240/80 MHz | A, S3 board JSON |
| flash / alkalmazáskeret | 16 MB / 6 553 600 bájt | A, target/partition build |
| motor GPIO default | 39,40,41,42 | A/P, TargetESP32s3 |
| motor GPIO dokumentált | 12,13,21,14 | D/P, FLOW-HOLD-V2 |
| input GPIO | 6 | A/P |
| buzzer | 5 | A/P |
| UART0 TX/RX | 43/44 | A/P |
| UART1 TX/RX default | 16/15 | A/P |
| UART2 TX/RX default | 18/17 | A/P |
| FLOW dokumentált | UART1 RX7 TX−1,115200,mask131072 | D/P |
| I2C SCL/SDA default | 10/9 | A/P |
| I2C dokumentált | 17/18 | D/P |
| I2C speed default | 800 kHz konfigurációérték | A/P; nem mért buszfrekvencia |
| SPI default | SCK12/MOSI11/MISO13,gyroCS8,baroCS7 | A/P; ütközhet a dokumentált motorokkal |
| IR input | 9 | A, fix S3 input; conflict admission |
| ADC feszültség/áram | 1/4 | A/P |
| motor protocol default | DISABLED | A/P, ModelConfig; preset módosíthatja |
| motor rate/async default | 480/0 | A/P |
| összehasonlító PWM setup | PWM/416/async1 | D/T/P, archivált audit |
| korábbi OneShot setup | ONESHOT125/2000/async1 | D/P |
| minCommand/minThrottle/maxThrottle default | 1000/1070/2000 | A/P |
| vizsgálati motorvégpont | 1130…1920 | D/T/P, MOTOR-ALLOCATION példa |
| motor poles / telemetry / servoRate | 14/0/0 | A/P |
| mixer / yawReverse | QUADX/0 | A/P |
| attitude priority | 1 | A/P, schema9 |
| roll/pitch source scale | 1,25/1,15 | A, constexpr, nincs önálló runtime paraméter |
| stick center | 1500 | A/P, input_mid |
| generic/yaw deadband | 3/3 | A/P; 5/15 kívánt példakonfig, nem automatikusan alkalmazott |
| min/maxCheck | 1050/1900 | A/P |
| RC elfogadási min/max | 885/2115 | A/P; nem azonos a per-channel1000/2000 calibrationnel |
| map | AETR-ből belső R/P/Y/T: yaw/throttle csere | A/P |
| input rateType | 3, ACTUAL | A/P |
| input rate R/P/Y | 20/20/30 | A/P; rateType szerinti paraméter |
| superRate R/P/Y | 40/40/36 | A/P |
| expo R/P/Y | 0/0/0 | A/P |
| failsafe delay | 4×0,1 s | A/P |
| gyro/accel ODR | 800/400 Hz az adott driverekkel | A; tényleges végrehajtási ráta nem következik belőle |
| loopSync / mixerSync default | 8/1 | A/P; nem szabad automatikusan800 Hz PID-et állítani |
| gyro/accel/board alignment | DEFAULT / DEFAULT / konfigurált boardtranszformáció | A/P; fizikai szerelés külön ellenőrzendő |
| roll P/I/D/F | 42/85/24/72 | A/P |
| pitch P/I/D/F | 46/90/26/76 | A/P |
| yaw P/I/D/F | 45/90/0/72 | A/P |
| level P/I/D/F | 45/0/0/0 | A/P |
| angle/rate limit | 55°/300°/s | A/P |
| I-limit / relax / cutoff | 30 / RP /15 Hz | A/P |
| TPA scale/breakpoint | 10/1650 | A/P |
| Blackbox device/mask/mode default | 0/0/0 | A/P; nincs automatikusan működő logger |
| blackboxPdenom constructor | 32 | A/P; CLI/lográta konverziót külön figyelni kell |
| FLOW hold enable/mode | 0/DIRECT | A/P |
| DIRECT gain X/Y | 0/0, valid signed−1…1 | A/P, dirty javítás |
| DIRECT deadband X/Y, LPF X/Y | 0/0;3/3 Hz | A/P |
| DIRECT roll/pitch limit | 1°/1° | A/P |
| FLOW stick override | 0,05 | A/P; külön az RC deadbandtől |
| FLOW timeout | 120 ms | A/P, szigorúan age<timeout |
| parser partial/sample timeout | 100/250 ms | A |
| FLOW swap/invert | 0/0/0 | A/P |
| velocity PI P/I X/Y | mind0 | A/P |
| velocity I-limit / szöglimit | 0,25° /1° tengelyenként | A/P |
| flow scale / rot coefficients | mind0 | A/P, kalibráció nélkül nem valódi sebesség |
| rotComp / heightOverride | 0/0 | A/P |
| velocity min/maxHeight | 0,1/3 m | A/P |
| velocity LPF / maxSpeed | 3 Hz /2 m/s | A/P |
| height baro/accel LPF | 1,5/8 Hz | A/P |
| height position/velocity gain | 2/1 | A/P |
| height outlier/noise threshold | 0,75/0,15 m | A/P |
| airborne activate/deactivate/dwell | 0,12/0,08 m /350 ms | A/P |
| baro timeout/camera offset | 500 ms /0 m | A/P |
| zero bias, calibration, integrátor | induláskor új állapot | R, nem EEPROM |

Az SPI-default és a dokumentált motorpin-egyezés nem bizonyít aktív GPIO-konfliktust: az aktivált perifériák és a betöltött mentés számítanak. A IR-default SDA9 ütközést a dokumentált admission kifejezetten elutasítja. Ezért a compile-default táblát nem szabad vakon a kész gép kapcsolási rajzaként használni.

A constructor `loopSync=8` értékét a `Model::sanitize` első, hibás/hiányzó tárolófejlécű I2C-induláskor1-re módosíthatja. Szinkron PWM esetén további loopSync/rate korrekció is történhet. Ez újabb oka annak, hogy a konstruktorban szereplő osztó, a mentett `pid_sync` és a futásidejű `status` három külön ellenőrzési pont.

## 18. Tesztek és igazolások

Ebben a dokumentációs munkában nem futott új firmware-build vagy native firmware-teszt. Az alábbiak korábbi, olvasott dokumentumok és helyi naplómaradványok eredményei. A hash-elt naplóinventár az eredménysorokat külön is megőrzi.

| Funkció / történeti szakasz | Teszt/scope | Dokumentált eredmény |
|---|---|---|
| L3G4200D | test_gyro_l3g4200d; driver/pin nélküli buszteszt | 4 driver teszt; kompatibilis ESP32 build80568 RAM/969593 flash |
| LSM accel | test_accel_lsm303dlhc; dekódolás/provider/fusion | 11-es szenzorkészlet, ESP32 siker |
| BMP/mag | test_baro_mag; referencia-kompenzáció, rövid olvasás | 21; altitude követéssel23 |
| FLOW parser | test_flow_uart; splitpontok, zaj, timeout, wrap | 29 összes fókuszált, később33 |
| MotionEstimator | test_motion_estimator | 52; ESP32 RAM81552/flash987001 |
| Timed stream | estimator/device regresszió | 65; ESP32 RAM82536/flash991461 |
| Packet diagnostic | packet/window regresszió | 71; ESP32 RAM83672/flash997025 |
| HOLD V1 | production Controller/Mixer és kapuk | 92; ESP32 RAM84192/flash1002197 |
| HOLD V2 | 35 hold eset +71 korábbi | 106; S3 flash956901 |
| HOLD persistence | codec/save/load/migráció, 48 hold eset | 119; S3 RAM91816/flash960201 |
| IR | test_ir_obstacle, pulse/gap/filter/conflict | 143 összes, ebből15 IR; S3 RAM93304/flash966717 |
| VELOCITY_PI | test_flow_velocity; rotation/PI/logging | 164; S3 RAM129960/flash980829 |
| Translation validation | capture/analysis/preview | 170; S3 RAM131688/flash988377 |
| Height | test_height_estimator és regresszió | 188; S3 RAM137296/flash1006337 |
| Történeti I2C safety | test_i2c_health + teljes harness | 344/344,15 suite |
| Történeti AIRMODE-kapu | velocity/height regresszió | 346/346; S3 RAM238280/flash1045877 |
| Történeti FLOW_ROLL | controller injection/cache/mailbox | 366/366; S3 RAM254184/flash1060381 |
| Történeti AHRS timing | tényleges Mahony/Madgwick,3/7ms,wrap/stale | 372/372; S3 RAM257224/flash1064069 |
| Történeti motorlánc-audit | Python inverse mix teszt | 3; firmware build nem szükséges |
| Történeti disarm audit | production mixer és encoder host | 10/10; perifériajel nem mérve |
| RC deadband | test_rc_deadband +15 suite teljes | 316/316; S3 RAM199432/flash1027641 |
| Mai allocator | production mixer + PID D-teszt | 327/327,11 új eset; RAM199432/flash1028705 |
| A/B allocator kapcsoló | CLI binding,EEPROM,legacy sweep | 332/332,5 új eset; RAM199448/flash1028821 |
| Dirty DIRECT módosítás | parser invalid/recovery,signed gain,gates | 336/336; RAM199448/flash1029425 |

A tesztszám csökkenése 372-ről316-ra nem önmagában regresszió: más revision és rollback után más suite-összetétel. Ugyanakkor az elhagyott tesztekhez tartozó védelem sem tekinthető megmaradtnak. A korai `pio test -e native` hibáit a dokumentumok nyíltan feltüntetik; azokat nem írjuk át sikernek a célzott tesztek alapján.

A `test_rc_deadband` production `Input.cpp` metódustesteket hostadapterrel fordít; a CLI A/B harness a production Param és binding részét emeli ki, nem a teljes soros CLI-transzportot emulálja. A mixer tesztek valódi production mixert használnak stub ESC-vel. Ezek erősebbek egy megismételt képlettesztnél, de nem elektromos validációk.

## 19. Nyitott mérnöki kérdések

### Szoftver

- A rollback után visszatért fix PID/fusion-időlépés és a jelenlegi tényleges ütemezés eltérése mérendő; a korábbi timing-fixet nem szabad meglévőként feltételezni.
- A visszavont ISR-flag inicializálás és RMT atomikus handoff konkrét diffben igazolt ellenőrzési tétel.
- A mai globális saturation I-freeze nem engedi az akkori korrekció szerinti leépülést; a kívánt szemantikát explicit döntéssel kell meghatározni.
- A queue shared-state modell nem őrzi meg az összes múltbeli szenzormintát; a frissességi garanciák revíziófüggők.
- Az ESP-NOW függőség RC-payload hosszellenőrzése külön tesztet érdemel; jelen vizsgálat nem módosította.
- A debug-ID-k rollback miatti új jelentése log/build metadata nélkül félreértelmezéshez vezethet.

### Hardver

- A saját motorvezérlő bemeneti specifikációja és disarmed stop/no-signal viselkedése nem igazolt.
- Valós pulse width/period/jitter és csatornák közti időeltérés hiányzik.
- A végleges VBAT/GND/védelmi topológia nincs repository-szinten bemérve.
- A sérült/javított propeller, akku/ESP rögzítés és súlypont állapota nem verziókezelt és nem különített kísérleti változó.
- A IMU tényleges orientációja/rig tengelye és a firmware koordinátarendszere közti végleges mérési jegyzőkönyv hiányzik.

### Szabályozás

- A rate-loop plantmodell, motorparancs→nyomaték dinamika, késés és pozitív/negatív authority nincs azonosítva.
- A közös allocator-scale nem különíti el tengelyenként az authority-vesztést.
- FLOW count/frame, méretskála és forgási mátrix fizikai validációja nem következik a zöld tesztekből.
- A barometrikus magasság és a kamera–talaj geometria korlátja kis magasságon különösen fontos, de a hiba nagysága nincs minden futásra megmérve.

### Mérés és történeti rekonstruálhatóság

- Nincs minden flight mellé pontos source hash + dirty patch + CLI dump + mechanikai állapot + szinkron videó.
- Nem igazolható egyetlen commitból, hogy a yaw-pörgés mikor kezdődött és mely változás okozta.
- Az augusztusi saját rendszer és az adóoldal története külön adatokra vár.
- Az október1-es visszanyert tree mtime-ja hasznos, de nem helyettesít signed/dátumozott commitot vagy telepített binárishasht.

## 20. Javasolt szakdolgozati ábrák

| Ábra | Mit mutasson? | Konkrét forrás |
|---|---|---|
| Történeti verziógráf | b10→fe36→fdb és külön rollback-tree, dirty ág | commits.csv,reflog,restore-provenance |
| RC bemeneti architektúra | alternatív PPM/serial/ESP-NOW, nem feltételezett soros lánc | Input.cpp,InputPPM,InputEspNow,Protocol.h |
| Szenzorbusz | 0x69/0x19/0x1E/0x77, külön provider | Hardware.h,driver begin/testConnection |
| Adatfrissességi architektúra | producer/queue/consumer,nominal vs measured dt történet | Espfc.cpp,main.cpp,02/03 control diff |
| QUADX geometria | fizikai hely/index/GPIO és R/P/Y oszlop | Mixers.h,FLOW-HOLD-V2,mai CLI dump szükséges |
| PID-egységtranszformáció | logged−410→−0,410→scale→395 µs | Pid.cpp,Model.h,Mixer.cpp,Blackbox.cpp |
| Legacy vs új allokáció | clip,collective shift,span scaling | MotorAllocation.h,production mixer tesztvektorok |
| FLOW frame bájtrajz | 14 mező,opaque byte-ok | Device/FlowUart.h,FLOW-UART-PHASE1 |
| DIRECT/VELOCITY_PI blokkdiagram | raw/bias/filter/rotation/height/PID injection | FlowHold.h,FlowVelocity.h,MotionEstimator.h |
| Magasság pipeline | baseline,median/PT1,IMU fusion,airborne gate | HeightEstimator.h,HeightSettings.h |
| Debug értelmezési ábra | 63…69 jelenlegi vs69…73 történeti | FlowLog.h,ModelConfig,archivált debugdocs |
| Mérési protokoll | props-off/rig/freeflight és bizonyítási határok | MOTOR-ALLOCATION és archivált auditok |
| Hardver táprajz | fizikai netek,protection,motorreturn | **Új rajz/mérés szükséges**, kód nem elég |
| Tesztkészlet fejlődése | fókuszált/full és rollback elkülönítve | build-test-log-evidence.json |

A tervábra és a mérési ábra felirata különbözzön. Például a PWM416 számított impulzusdiagram „forrásból számított”, ne „oszcilloszkóppal mért” legyen. A korábbi flight-review grafikonokat a nyers fájl hashével és a kiválasztott időablakkal kell közölni.

## 21. Forrásbizonyíték-táblázat

| Téma | Dátum / bizonyító erő | Commit/állapot | Fájlok | Függvény/osztály | Bizonyíték |
|---|---|---|---|---|---|
| Saját ág kezdete | 09-24 commit/reflog | b10b428 | git-context.txt | Git ancestry | Első saját időszakbeli commit, korábbi basecheckout |
| Gyro | 09-24 commit | b10b428 | Device/GyroL3G4200D.h,docs/L3G4200D.md | begin/readGyro/getGyroScale | 0x69,D3,800Hz,0,070 |
| Accel | 09-24 lognyom;10-06 commit | fe36de3 | AccelDevice.h,AccelLSM303DLHC.h,Hardware.h | begin/readAccel | Önálló provider,12bit,400Hz |
| Baro/mag | 09-27 lognyom | fe36de3 | BaroBMP085.h,MagLSM303DLHC.h | compensation/readMag | Endianness,OSS3,XZY/Z-skála |
| FLOW parser | 09-27 lognyom | fe36de3 | FlowUart.h,SerialManager.cpp | parser/update | 14byte,exclusive UART,timeout |
| Diagnosztika | 09-28/29 lognyom | fe36de3 | MotionEstimator.h,MotionStream.h | motion/format/capture | Bias,stream,frame timing |
| V1 | 09-29 lognyom | fe36de3 | FlowHold.h,Controller.cpp | update/outerLoop | X→roll offset |
| V2 | 10-01 lognyom | fe36de3 | FlowHold.h,FLOW-HOLD-V2.md | update | Y→pitch,swap,override |
| Tartós FLOW | 10-01 lognyom | fe36de3 | Storage.h,ModelConfig.h | save/load/codec | Append-only migráció |
| IR | 10-01 lognyom | fe36de3 | IrObstacle.h,Sensor/IrObstacleInput.* | edge/decode | GPIO9,megfigyelés |
| Velocity | 10-01 lognyom | fe36de3 | FlowVelocity.h,FlowGyroWindow.h | FlowVelocityPi | Forgási levonás,frame PI |
| Height | 10-01/02 lognyom | fe36de3 | HeightEstimator.h,HeightSettings.h | estimator/gate | Relatív baseline és eligibility |
| I2C safety | 10-02 lognyom | fe36de3,ma visszavonva | I2C-SENSOR-SAFETY archive,SensorHealth.h akkori | freshness/recovery | Timeout/disarm/fresh-sample |
| AIRMODE FLOW | 10-02 lognyom | fe36de3,ma eltér | FLOW-AIRMODE-ACTIVATION archive | gate | Airborne bypass,ANGLE marad |
| Guard/reliability | 10-03 lognyom | fe36de3 | FLOW-GUARD-RECOVERY és RELIABILITY archive | validity/cache/mixer | Rejection18/19,cache,authority |
| Oct3 repülésreview | logdátum,riport | fe36de3 | FLIGHT-LOG-REVIEW-20261003,JSON | review script | 87fájl/86tartalom,korlátozott következtetés |
| CONTROL_TIMING | 10-04 lognyom | fe36de3,ma nincs | ControlTiming.h akkori,CONTROL-TIMING archive | event stats | Actual dt,software apply |
| Mért PID dt | 10-04 lognyom | fe36de3,ma visszavonva | CONTROL-TIMING-FIX,Pid/Filter/Espfc | update | Elapsed dt,queue drain |
| AHRS dt | 10-04 lognyom | fe36de3,ma visszavonva | ATTITUDE-TIMING-REVIEW,Fusion | update | Új accel seq és elapsed dt |
| I unwind | 10-04 lognyom | fe36de3,ma visszavonva | ITERM-RECOVERY,Pid.cpp | update | Telítéskor nulláig engedett leépülés |
| RMT atomic | 10-04 lognyom | fe36de3,ma visszavonva | MOTOR-OUTPUT-AUDIT,EscDriverEsp32 | write/transmitOne | Per-channel atomic slot |
| Motorlánc | 10-05 dokumentumdátum | fe36de3 | RATE-MOTOR-CHAIN-AUDIT,JSON | inverse mix | 7ablak,előjel-egyezés |
| PWM416 | 10-06 audit/log | ZIP,fe36 utáni munkafa | PWM-416-AUDIT archive | analog encoder | Jelcsalád-összehasonlítás |
| Disarm | 10-06 audit/log | ZIP | DISARM-MOTOR-AUDIT archive | _stop/writeOutput | Nem igazolt bypass,1000 nem csend |
| Rollback | 10-06 mentés | tree6ee75dc3 | restore-provenance/ZIP | Git tree recovery | Okt1mtime,nem dated commit |
| RC deadband | 10-07 log | fdbd120 | RcDeadband.h,Input,Msp,Storage,Blackbox | processInputs/MSP | Független yaw,raw Receiver |
| Allocator | 10-08 log | fdbd120 | MotorAllocation.h,Mixer.cpp | allocateMotors/updateMixer | Shift/span/limit és debug69 |
| Allocator A/B | 10-08 log | fdbd120 | ModelConfig,Storage,Cli | mixerAttitudePriority | schema9,legacy switch |
| Legújabb commit | 10-08 commit | fdbd120 | 03-rollback-and-rebuild* | Git diff | Nem lineáris bővítés,számos törlés |
| DIRECT signed/invalidation | 10-08 lognyom,10-11 snapshot | dirty | FlowHold.h,FlowUart.h,2teszt,újdoc | valid/parser/format | Negatív gain,invalidálás,336teszt |

## A. Rövid projektösszefoglaló

A vizsgált drónprojekt egy ESP-FC fork szenzor-, adatgyűjtési és vezérlési bővítése. A 2026. augusztus 1. utáni saját munka első biztos Git-pontja szeptember 24.; az augusztusi saját hardverállapotot a tároló nem dokumentálja kellően. Az upstream ágak elérhető augusztus–szeptemberi változásait ezért nem lehet a projekt saját fejlődésének tekinteni. A helyi ágon három nagy commit sűríti a történetet, a részfeladatokat dokumentumok és build-/tesztnaplók bontják tovább.

Az első érdemi integráció az L3G4200D gyro támogatása volt. A szenzor saját regisztereit, azonosítóját, 0,070 °/s/LSB érzékenységét és 800 Hz-es üzemét külön driver kezeli. Mivel nem tartalmaz gyorsulásmérőt, az LSM303DLHC accel külön providerként került a rendszerbe. Ezt a BMP085/BMP180 barométer kompenzációjának, byte orderének és konverziós ütemezésének javítása, valamint a magnetométer eltérő tengelyrendjének és érzékenységének kezelése követte. A szenzorok összekapcsolása valódi implementációs eredmény, de az érzékelők felismerése és a stabil repülés két külön validációs szint maradt.

A FLOW fejlesztés tudatosan több lépcsőből állt. Először kizárólag a 14 bájtos, `77 0E … 99` UART keretezés, a signed X/Y és repeat mezők, a frissesség és a hibaszámlálók kerültek be. A modul egyes bájtjainak jelentése, checksumja és fizikai egysége nem vált bizonyítottá. Ezt diagnosztikai összegzés, mozgásbecslés, nulla-kalibráció, kontrollált capture és stream követte. A nyers mezők közvetlen szabályozásba engedése előtt kialakult az érvényességi és megfigyelési infrastruktúra.

A DIRECT FLOW HOLD V1 X-ből roll-szögeltolást készített. V2 hozzáadta a Y/pitch ágat, source-invert/swap lehetőséget és külön pilot override-ot. A bias–deadband–LPF–gain–clamp lánc a meglévő ANGLE célértékéhez ad, nem közvetlenül a motorokat vezérli. A későbbi VELOCITY_PI külön becslési út: gyroablakból származó forgási korrekciót, kalibrált skálát és magasságot használ, majd friss FLOW mintánként PI szögkorrekciót képez. A magasságbecslés relatív baro/IMU-fúzió; nem valódi talajtávolság-szenzor és nem throttle-alapú altitude hold. Az IR panel pulse-dekódere megfigyelő modul maradt, automatikus kitérővezérlés nélkül.

Október 2–4. között a fejlesztés a megbízhatóság és vezérlési architektúra felé bővült: szenzorfrissesség, I2C-határidők és recovery, valódi controller/gyro/PID/output időközök, mért PID- és AHRS-időlépés, integrátorleépülés és atomikus motorparancs-átadás készült. A naplók és auditok központi megállapítása az volt, hogy a konfigurált 800 Hz nem helyettesíti a tényleges időzítés mérését, a Blackbox motor[] pedig parancsot jelent, nem mért fordulatot vagy tolóerőt. A korai departure és a becsapódás elkülönítése, illetve a módflag-ek helyes értelmezése több félrevezető magyarázatot korrigált.

A motorprotokoll kérdésében az ONESHOT125/2000 Hz és a korábban jelentett 416 Hz-es, körülbelül1–2 ms pulse-család jelentősen eltért. A PWM416 audit a meglévő RMT driverrel adható hullámformát számszerűsítette, de nem állította, hogy ezzel a saját motorvezérlők dinamikája vagy a repülési hiba bizonyítottan megoldódott. A disarmed frontmotor-indulási beszámoló ellenére a source audit nem talált rejtett IMU→motor bypass-t. Megmutatta viszont, hogy a1000-es stop command továbbra is elektromos PWM impulzus, amelynek jelentése az egyedi paneltől függ.

Október 6-án visszaállítás történt egy október1-i időnyommal rendelkező tree-re. Ez a történet fontos törése: nem csak FLOW-részek, hanem mért időlépés, szenzorvédelem és motorhandoff-javítások is visszakerültek régebbi állapotba. A későbbi commit ezért egyszerre őriz új funkciókat és számos visszavonást. A mai ágról nem lehet azt mondani, hogy minden korábbi javítást tartalmaz.

A visszaállítás után a független yaw deadband valódi end-to-end támogatást kapott: MSP read/write, CLI, commandfeldolgozás, schema8 és Blackbox header. Az új motorallokátor pedig a kért tengelydifferenciált először collective-eltolással próbálja megőrizni, és csak túl nagy span esetén skáláz. A schema9-es A/B kapcsoló legacy összehasonlítást tesz lehetővé. A jelenlegi roll/pitch mixerforrás szorzó1,25/1,15; a motorparancs-skála magyarázza, hogy a Blackbox−410 nem ±410 µs. Az új MOTOR_ALLOCATION debug a shiftet, span-t és elveszett authority-t külön láthatóvá teszi.

A legújabb, még nem commitolt munka a már létező DIRECT V2 minimális javítása: előjeles gain, hibás frame után a régi sample invalidálása és explicit állapotmezők. A hozzá tartozó helyi napló336/336 native tesztet és sikeres S3 buildet rögzít. Ez jelentős szoftveres ellenőrzés, de nem teljes repülési tanúsítás. A következő rekonstrukciós kör fő hiányai az adóoldal forrása, a tényleges bekötés és táprajz, a repülésekhez párosított build/config/log/video, valamint a saját motorvezérlők bemeneti és terhelt mechanikai válasza.

## B. Kronologikus mérföldkőjegyzék

1. **08-01…09-23:** saját projektállapot nem igazolható; külön upstream lista áll rendelkezésre.
2. **09-24 19:49:** klón; **19:50:** régebbi base és saját gyroág.
3. **09-24 20:14:** `b10b428` L3G4200D commit.
4. **09-24 este, log:** LSM303DLHC accel és külön provider.
5. **09-27 délután, log:** BMP/mag, OSS3, altitude trace.
6. **09-27 este, log:** FLOW UART phase1,29teszt.
7. **09-28, log:** FLOW accumulation33, motion phase252, calibration stream.
8. **09-29, log:** timed stream65, packet diagnostic71, HOLD V192.
9. **10-01 kora délután, log:** S3 V2106, capture, persistence119, startupcal.
10. **10-01 este, log:** IR143, velocity164, translation170, height188 és javítások.
11. **10-01 23:57:** később visszanyert tree lokális mtime-ja; nem commitdátum.
12. **10-02, log:** ground/height replay, I2C344, AIRMODE346.
13. **10-03, log:** ground-transition/fallback/persistence/reliability/guard; flight-review adatok.
14. **10-04, log:** FLOW_ROLL, CONTROL_TIMING, measured dt, AHRS, I recovery, RMT atomic, motor mapping.
15. **10-05, dokumentum:** közös rate→motor audit.
16. **10-06 12:25:** `fe36de3` gyűjtőcommit.
17. **10-06 12:26:** `pwm_change` checkout.
18. **10-06 déltől, audit/log:** PWM416 és disarm source/encoder ellenőrzés.
19. **10-06 15:18-as mentésnév:** rollback előtti teljes mentés, pre-Oct02 tree helyreállítása.
20. **10-07 12:14–12:16, log:** deadband316, S3 build.
21. **10-08 09:34, log:** allocator327.
22. **10-08 13:37–13:40, log:** A/B kapcsoló332.
23. **10-08 14:19:** `fdbd120`, mai HEAD.
24. **10-08 14:34, log:** DIRECT signed/invalidation336.
25. **10-11:** jelen jelentés; a DIRECT változás még dirty, firmware nem módosítva.

A teljes upstream/saját commitlista a CSV-ben, az összes125 vizsgált helyi log időbélyege és eredménye a JSON-mellékletben van; így a rövid mérföldkőlista mögötti kisebb ismételt/hibás buildkísérletek sem vesznek el.

## C. Kérdések a beszélgetésekből történő későbbi rekonstrukcióhoz

1. Mi volt ténylegesen összeépítve 2026-08-01-én, és van-e akkori kép, sketch vagy dump?
2. Volt-e Xbox-kísérlet; mely fájl/commit, milyen átviteli protokoll és miért maradt el?
3. Melyik RadioMaster/adó használt milyen PPM vagy soros sorrendet; hol az adó-ESP32 forrása?
4. Mikor került fizikailag S3/T-Energy a gépre, és milyen firmware-binárisok lettek ténylegesen feltöltve?
5. Pontosan mely felszállás volt először yaw-instabil; mi volt előtte és utána az egyetlen változó?
6. Mikor és hogyan sérült/javult/cserélődött a propeller, és mely logok tartoznak az egyes állapotokhoz?
7. Mikor változott az IMU rögzítése, orientációja vagy a rig forgástengelye?
8. Mi volt a roll1,25 és pitch1,15 szorzó közvetlen kísérleti indoka? A repository alapján a motiváció nem állapítható meg egyértelműen.
9. Mely eredeti szeptemberi hullámformát mérték pontosan melyik motorpanelen és milyen parancsnál?
10. A 1130 küszöb csak indulás vagy tartós üzem volt, milyen akkufeszültséggel és propellerrel?
11. Mely teszteken volt tényleges ANGLE/AIRMODE/FLOW active, nem csak a GUI-ban kiválasztott?
12. Mi indokolta a teljes rollbacket az egyedi változtatások A/B visszavonása helyett?
13. A rollback után mely EEPROM-mezők maradtak meg, és történt-e defaults/reset vagy kézi visszaírás?
14. Vannak-e ismert elmozdulás/magasság/forgatás FLOW kalibrációk teljes nyers kimenettel?
15. Melyik videó melyik logszegmenshez tartozik, és mi a közös szinkronesemény?
16. A motor-tápág pontosan mely pontokon kerüli meg vagy használja a védelmet; mikor változott ez?
17. Volt-e terhelt RPM/thrust mérés, vagy minden motorválasz csak szemrevételezés volt?

## D. A második vizsgálati körhöz szükséges állományok

- A saját adóoldali ESP32 projekt teljes forrása, függőségverziói, kapcsolási rajza; Xbox/PPM kísérleti sketchek, ha léteznek.
- Augusztusi–szeptemberi képek, jegyzetek és konfigurációmentések valódi dátummal.
- Minden releváns firmware `.bin/.elf`, buildlog, teljes commit hash és dirty patch; a telepítés időpontja külön.
- Repülésenként BBL, minden belőle exportált CSV, CLI `dump`, `status`, pin/mixer/protocol beállítások, battery/propeller/rig megjegyzés.
- Az október3-i87 CSV, október4-i felszállások és október6–8-i riges sorozatok eredeti fájljai, hogy a korábbi jelentések számításai újraellenőrizhetők legyenek.
- A videók eredeti, nem újrakódolt állománya és loghoz rendelése; első elemelkedés, külső érintés és impact külön jelölése.
- A motorvezérlőpanelek kétoldali makróképei, IC-feliratok, vezeték-/csatlakozótérkép.
- Tápellátás netenkénti rajza: cella+/−,védett+/−,ESP-GND,motor-GND,USB,szintillesztők,ADC-osztó.
- Az egytengelyes rig méretei, forgástengelye, súlyponttávolság, rögzítés és mechanikai ellenállás leírása.
- FLOW nyers HEX/capture, ismert elmozdulás és magasság, állóbaseline és külön tiszta roll/pitch forgatás.
- Esetleges elektromos mérés exportja: mind a négy parancsvonal pulse width/period/jitter, mérőföld helye, parancsérték, akkufeszültség. Fotó esetén idő- és feszültségskála is legyen látható.
- A visszaállítás előtti ZIP-ek és provenance változatlan másolata; ezek nélkül a commitok közötti kísérleti állapotok egy része elveszne.

**Dokumentumállapot:** bizonyítékokra épülő első repository-rekonstrukció. A hiányzó hardveres és beszélgetési eseményeket nem helyettesíti feltételezett történettel.
