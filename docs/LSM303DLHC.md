# Külön LSM303DLHC accelerometer az L3G4200D mellett

Alap: `b10b428` (a `120a1a6` checkout és az elkészült L3G4200D-támogatás).
A gyro valódi hardveres működését a felhasználó igazolta. Az új accelerometer
hardveres ellenőrzése még hátravan; feltöltés nem történt.

## Adatút és a minimális szétválasztás

Korábban a `ModelState::gyroDev` volt az egyetlen IMU-provider.
Az `AccelSensor::begin()` ezt vette át, a `read()` azon hívta a `readAccel()`-t.
A nyers `VectorInt16` skálája fixen `16 * ACCEL_G / 32768` volt.

Most a `GyroDevice` az új, szűk `AccelDevice` interfészt is megvalósítja.
A kombinált IMU-k meglévő `readAccel()` implementációja változatlan.
Az alapértelmezett accel-skála a korábbi ±16 g skála, az alapértelmezett
rate-korlát a korábbi ütemezést hagyja érvényben. A külön
`ModelState::accelDev` az LSM303DLHC-re vagy a kombinált IMU-ra mutathat.
Az L3G4200D `hasAccel()==false` miatt nem válik accel-forrássá.

```text
L3G4200D -> GyroSensor -> state.gyroImu [rad/s] --+
                                                +-> meglévő Fusion -> state.angle
LSM303DLHC -> AccelSensor -> state.accel [m/s²] --+
```

Az `AccelSensor` végzi a skálázást, a tengelyigazítást, a meglévő FIR/LPF
szűrést és a meglévő offset-kalibrációt. Az `ACCEL_G` értéke 9.80665 m/s².
A driverben nincs bias vagy fizikai drónorientáció.

A `SensorManager` accel-ütemezése és a Fusion-kód változatlan. A Fusion
az `accelActive()` alapján kapja meg az adatot, a meglévő Mahony/Madgwick
implementációt használva. Az MSP_RAW_IMU már eddig is a skálázott gyorsulást
küldte 2048 count/g formában, az MSP_ATTITUDE pedig a `state.angle` szögeit;
ezért a Configuratorhoz nem kellett új protokoll vagy AHRS.

## Módosítások és ellenőrzésük

| Fájl | Mit / miért / illesztés | Ellenőrzés |
| --- | --- | --- |
| `Device/AccelDevice.h` | Közös accel-olvasás, típus, g/count skála, rate-korlát; az eddigi konfigurációs számértékek megmaradnak | régi provider és enum/név tesztek |
| `Device/GyroDevice.h` | Az accel-interfész öröklése és típusleképezése; a régi driverek átírása nélkül | BMI160 provider és L3G regresszió |
| `Device/AccelLSM303DLHC.h` | I2C detection, init, előjeles 12 bites olvasás, saját skála/rate | fake busztesztek, hardveren nyugalmi 1 g |
| `ModelState.h` | Külön futásidejű accel-pointer | gyro/accel eltérő pointer teszt |
| `Hardware.h` | `detectAccel()` a gyro után; AUTO / NONE / explicit LSM303DLHC | logs, status, hiányzó szenzor |
| `Sensor/AccelSensor.h` | A kiválasztott accel-provider olvasása és skálája; rövid olvasás nem szűrhető új mintaként | m/s², előjel, hiba és alignment teszt |
| `Model.h` | Polling maximum az accel ODR szerint; accel-LPF a saját mintafrekvenciáján | 800 Hz gyro mellett 400 Hz accel, 2500 µs |
| `Cli.h` | Külön accel-lista, meglévő `accelAlign` bekötése, accel megjelenítése a statusban | CLI-parancsok, újraindítás utáni értékek |
| `test/imu.ini`, `test/imu_sources.py`, új accel-tesztek | Elkülönített native build a valódi sensor/Fusion forrásokkal | 11/11 teszt sikeres |

A konfiguráció tárolási mérete változatlan: az `accelDev` és `accelAlign`
mezők már léteztek. Az `LSM303DLHC` új accel-értéke 10; nem kerül a gyro-listába.
Az új `accel_align DEFAULT` örökli a `gyro_align` értékét, így a korábbi közös
alignment megmarad. `CW0` explicit forgatás nélküli accel-beállítás;
a többi CW/FLIP érték a meglévő `BaseSensor::align()` leképezését használja.
A közös board alignment ezután mindkét szenzorra alkalmazódik.

## Detection és hardverkonfiguráció

A driver a [gyártói adatlap](https://www.st.com/resource/en/datasheet/lsm303dlhc.pdf)
(DocID018771 Rev 2, 2.1, 5.1, 7.1 és 7.2.8 fejezet) alapján készült.
A balra igazított reprezentációt és az auto-increment olvasást a
[Pololu referencia](https://github.com/pololu/lsm303-arduino/blob/master/LSM303.cpp)
is megerősíti.

- 0x19-en CTRL_REG1_A olvasható, 0x1E-en a három ID-byte `48 34 33`.
  Ez családazonosítás, nem kizárólagos DLHC-bizonyíték: például külön kompatibilis
  accel és HMC magnetométer kombinációja is megfelelhet. Az ismert hardverre
  szánt driver ezt dokumentált feltételezésként használja.
- Nincs kitalált accel WHO_AM_I. A 0x1E címen kizárólag három ID-olvasás történik;
  nincs konfigurációs írás vagy mágneses mintavétel.
- CTRL_REG1_A = 0x77: 400 Hz, LPen=0, XYZ engedélyezve.
  CTRL_REG4_A = 0x88: BDU, little endian, ±2 g, high resolution.
- HPF/FIFO/interrupt útvonalak kikapcsolva; a gravitáció DC-komponense megmarad.
  Inicializálás után a CTRL1/CTRL4 visszaolvasása is kötelező.
- Egy 6-byte olvasás 0xA8-tól; a nyers 12 bites érték előjelesen dekódolva.
  Skála 0.001 g/count, tehát 1000 count = 1 g. ±2 g az első asztali mérföldkő
  tartománya; erős gyorsításnál telíthet.

AUTO esetén először a detektált kombinált IMU accel-része marad a forrás.
Ha ilyen nincs, a rendszer az LSM303DLHC-t keresi. Az explicit
`accel_dev LSM303DLHC` mindig a külső eszközt kéri; sikertelen detection esetén
nem vált csendben belső accelre. `accel_dev NONE` kikapcsolja az accel-forrást.
A külső driverhez `accel_bus AUTO` vagy `I2C` kell. A régi kombinált
IMU-választások korábbi viselkedése változatlan.

A gyro 800 Hz-es órájából a scheduler 400 Hz accel-rate-et állít elő,
függetlenül a 100 Hz-es PID-loop rate-től. Más gyro-óránál egész osztóval
legfeljebb 400 Hz lesz a polling; a chip ODR-je fix 400 Hz marad.
Az órajelek nincsenek hardveresen szinkronizálva, nincs FIFO vagy DRDY interrupt.
BDU a byte-párok koherenciáját védi. Rövid olvasásnál az utolsó érvényes
vektor marad meg; új futásidejű szenzorhiba-failsafe nem része ennek a munkának.

## Build és tesztek

```text
pio run -e esp32
pio test -c test/imu.ini -e native
git diff --check
```

ESP32 build: SUCCESS, Espressif32 6.10.0, Arduino-ESP32 2.0.17,
LOLIN32. A felhasználó meglévő platformio.ini-rögzítése változatlan.
Az utolsó buildben nincs warning. A teljes native projekt korábban feltárt
Windows/ArduinoFake CLI overload problémáját a célzott környezet kikerüli;
a teljes régi tesztcsomag újbóli sikerét nem állítjuk.

Célzott tesztek: 7 új és 4 meglévő gyro-teszt, mind sikeres. Lefedés:
ID/hiányzó eszköz/SPI kizárás, init-írás és visszaolvasás hibája,
előjel és 12 bites határértékek, rövid olvasás, kombinált provider/NONE,
valódi AccelSensor skálázás/alignment, külön gyro/accel pointerek,
és valódi Mahony/Madgwick 30° roll/pitch beállás szintetikus I2C-mintákból.

Naplok: `.pio/lsm303dlhc-build.log`, `.pio/lsm303dlhc-tests.log`.
Firmware: `.pio/build/esp32/firmware.bin`; összevont kép:
`.pio/build/esp32/firmware_0x00.bin`. Teljes feladatdiff:
`.pio/lsm303dlhc.patch` (a felhasználó platformio.ini-változása nélkül).

## Valódi hardveres próba, propellerek nélkül

1. Mentsd a jelenlegi konfigurációt. Ellenőrizd:
   `get pin_i2c_sda` = 25, `get pin_i2c_scl` = 26. Ezeket a kód nem módosítja.
   Ellenőrizd az `i2c_speed` értéket is: az adatlap legfeljebb 400 kHz-et ad meg;
   ha még a projekt 800-as alapértéke él, az asztali teszthez `set i2c_speed 400`.
2. Az accel első explicit próbájához:

   ```text
   set accel_bus I2C
   set accel_dev LSM303DLHC
   save
   ```

   Újraindítás után `logs`: `I2C DETECT LSM303DLHC Y`, `ACCEL INIT` cím 25
   (decimálisan, azaz 0x19), 400 Hz / 2500 µs. `status` várható eszközsora:

   ```text
   devices: L3G4200D/I2C, LSM303DLHC ACCEL/I2C, NO_BARO, NO_MAG
   ```

3. A gyro 800/800 Hz-es órajele/rate-je, a 100 Hz-es loop/mixer és a működő
   gyro-grafikon maradjon meg. A `NO_GYRO` ne térjen vissza. A meglévő
   `mag_dev NONE` / `baro_dev NONE` beállítások maradjanak érvényben.
4. Nyugalomban az Accelerometer grafikon vektorhossza kb. 1 g legyen.
   Hat oldalra fordítva a domináns tengely rendre ±1 g közelébe kerüljön.
   `debug_mode ACCELEROMETER` nyers értékeinél ez kb. ±1000 count.
   Forgatáskor a gravitáció komponensei folyamatosan cserélődjenek.
5. Ellenőrizd az előjeleket és a gyro/accel közös koordinátarendszerét.
   Ha a két chip fizikailag eltérően áll, csak az accelhez állíts megfelelő
   `accel_align CW...` értéket. A működő `gyro_align` értéket ne használd az
   accel külön elfordulásának javítására. DEFAULT továbbra is örököl.
6. Korábbi accel-offsetek esetén `cal reset_accel`, majd `save` törli és menti
   az accel-biást. Helyes alignment mellett, vízszintesen és mozdulatlanul
   futtasd a `cal gyro` parancsot: ebben a checkoutban ez az aktív accel
   kalibrációját is indítja. Várd meg a befejezést; a rendszer megtartja
   a +Z gravitációt, és a meglévő mentési mechanizmussal tárolja az offsetet.
7. `get fusion_mode`: a meglévő `MAHONY` vagy `MADGWICK` legyen aktív.
   A Setup 3D modell roll/pitch mozgása kövesse a döntést. Magnetométer nélkül
   a yaw abszolút iránya nem korrigált, ezért annak sodródása nem accel-hiba.
8. Ismételd meg hideg indítás és MCU-reset után; figyeld az I2C hibaszámlálót.
   Próbáld az `accel_dev AUTO` beállítást is. Hiányzó/hibás accel esetén ne
   legyen hamis accel-jelenlét, a gyro továbbra is működjön. Ez még asztali teszt.

A PID, rate/angle controller, mixer, motor, arming, failsafe, receiver,
L3G4200D driver, magnetométer- és barométerfeldolgozás nincs módosítva.
