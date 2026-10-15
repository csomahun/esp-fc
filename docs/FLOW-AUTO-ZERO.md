> Historical implementation notes below. The 100-count noise threshold and immediate
> 100-sample acceptance are superseded by [FLOW-BIAS-VALIDATION.md](FLOW-BIAS-VALIDATION.md):
> 10-count sigma limit, contiguous windows, and 50 independent validation samples.

# Automatikus FLOW-nullpontkalibráció

## Ellenőrzött kiindulási állapot

A `MotionEstimator` biasX/biasY és biasCalibrated adatai RAM-ban vannak.
A `Model::save` a ModelConfig konfigurációt menti, nem ezeket az adatokat.
Reboot vagy teljes áramtalanítás után új kalibráció szükséges. A korábbi kódban
már volt induláskori automatikus kalibráció, de nem volt menthető kikapcsolása,
IMU-alapú nyugalomellenőrzése és az első ARM utáni újrapróbálkozást tiltó retesze.

## Működés

A SerialManager inicializálása egyszer, minden bootkor indítja az állapotgépet.
Nincs USB/CLI-függősége. A tápforrás megváltozása önmagában nem indít kalibrációt;
a tényleges processzor-reset igen. Egyes USB-csatlakoztatási/reset-mechanizmusok
újraindíthatják a panelt: ezt az uptime és a build_info segítségével külön kell ellenőrizni.

- Alapértelmezés: `flow_auto_zero_on_boot = 1`.
- 1,5 s indulási várakozás után legfeljebb 8 s hosszú mintagyűjtési kísérlet indul.
- WAIT_SENSOR: még nincs használható flow-minta; WAIT_STATIONARY: nincs igazolt
  IMU-nyugalom; collecting: mintagyűjtés; READY: érvényes bias.
- 100 különböző, érvényes, megbízható időzítésű, 250 ms-nál frissebb UART-minta
  szükséges. 25 Hz-en ez kb. 4 s gyűjtés, összesen kb. 5,5–6 s ideális indulás.
- Az IMU legfeljebb 50 ms-os lehet. A szögsebesség vektornormája legfeljebb
  0,05 rad/s (kb. 2,86 fok/s); a gyorsulás normája 9,80665 ± 0,5 m/s².
- Gyűjtés közbeni mozgás vagy IMU-adatvesztés megszakítja a kísérletet.
  Az első ARM előtt automatikusan újrapróbálkozhat 1 s várakozás után.
- ARM-állapot **vagy ARM-kapcsolókérés** megszakítja a folyamatot, és az adott
  boot hátralévő részére letiltja az automatikus újrapróbálkozást. Disarm után
  kézi kalibráció továbbra is indítható.

A közös kézi/automatikus algoritmus Welford-féle átlagot és populációs szórást
számol X/Y tengelyenként. A korábbi 100 nyers egységes szóráshatár megmaradt;
a 45–53 egység körüli zajt nem tiltja. Nincs új outlier-szűrő. Csak a teljes,
sikeres statisztika válik érvényes biasszá. Sikertelen pótlás után a régi bias
sem aktiválódik újra. A számok diagnosztikai célból látszhatnak, de a
`calibration_valid` státuszmező (belsőleg `biasCalibrated`) dönti el az érvényességet.

A hibás UART-frame-eket a parser eldobja; külön `uart_invalid_frames` számláló
jelzi őket. A `samples_rejected` a kalibrálóhoz eljutott, de elutasított mintákat
jelenti; a két számláló nem ugyanaz. Az azonos sorszámú minta nem számít kétszer.

Érvényes kalibráció nélkül a meglévő FlowHold kapu `bias_uncalibrated` okkal
inaktív marad. A `flow_hold_enable`, a további aktiválási feltételek, a FLOW
timeoutok, a PID, a mixer és a motorvezérlés nem változtak. Ez nem új arming-tiltás.

## Kezelés

Egyszeri konfiguráció, majd a felhasználó által végzett újraindítás:

```text
set flow_auto_zero_on_boot 1
save
reboot
```

A drón legyen mozdulatlan, lefelé néző szenzorral, álló, mintás felület fölött.
A funkció nem indít motorokat. Feltöltés után először légcsavar nélkül ellenőrizd:

```text
get flow_auto_zero_on_boot
flow_calibration_status
flow_hold_debug
```

Kb. 6 s után normál esetben READY, 100 elfogadott minta és érvényes bias várható.
A státusz közli a konfigurált és az aktuális bootban használt engedélyezést,
állapotot, mintaszámot, elutasításokat, biasokat, szórást, időt, eredményt/okot,
flow-frissítési frekvenciát, mintavaliditást és a roll/pitch aktivitást.
A READY önmagában nem jelenti, hogy a FLOW szabályozás is aktív.

Kikapcsolás a következő boottól:

```text
set flow_auto_zero_on_boot 0
save
reboot
```

A `set` nem indít új kalibrációt futás közben. Kézi használat disarm állapotban:

```text
flow_zero_reset
flow_calibrate_zero
flow_calibration_status
```

A reset törli a bias érvényességét és megállítja az automatikát az adott bootra.
A kézi start átveszi a folyamatot és új gyűjtést kezd; ARM mellett elutasítja.
A kézi hiba után nincs automatikus újrapróbálkozás. A `flow_debug` és
`flow_hold_debug` továbbra is használható. A bias megőrzéséhez **ne rebootolj**
kézi kalibráció után; a save nem menti a biast. Az automatikus kalibráció nem ír flash-t.

## Fájlok és ellenőrzés

- `MotionEstimator.h`: közös kalibráló állapotgép, nyugalom/ARM-kapuk és diagnosztika.
- `SerialManager.cpp`: konfigurált bootindítás, aktuális ARM-kérés átadása.
- `ModelConfig.h`, `Storage.h`: append-only schema10, egy 4 bájtos opció;
  a korábbi elfogadott sémák migrációja megmarad, hiányzó/hibás opció alapértéke 1.
- `Cli.h`: opció, kézi ARM-kapu, kibővített státusz.
- `test_flow_hold`: boot, letiltás, migráció/save/load, zajos valódi UART-frame-ek,
  duplikáció, mozgás, ARM, kézi kezelés, bias tényleges DIRECT-levonása és timeout.
- `test_motion_estimator`: friss IMU-val végzett mintavalidálás.
- `test_height_estimator`, `test_rc_deadband`: schema10 mentési elvárás.

Futtatás: `pio test -c test/all_native.ini -e native` és `pio run -e esp32s3`.
Naplók: `.pio/auto-zero-tests.log`, `.pio/auto-zero-build.log`. Nincs automatikus flash.

Végső eredmény: 345/345 natív teszt sikeres; ESP32-S3 SUCCESS.
RAM: 199520/327680 bájt; flash: 1032561/6553600 bájt.

## Korlátok

A natív tesztek és a forrás USB-független indulási útvonalat igazolnak, nem fizikai
akkumulátoros/USB-s hardvertesztet. Valós CPU-időt nem mértek a panelen; a feldolgozás
nem blokkol, mintánként állandó munkát végez, nem vár 100 mintára egy ciklusban.
Az IMU nem tudja kizárni az egyenletes sebességű eltolást vagy a talaj mozgását.
A drónnak ténylegesen állnia kell. A nyugalmi IMU-küszöbök és a kalibráció sikere
hardveren ellenőrizendő. A sikeres nullpontkalibráció nem igazolja a repülési
stabilitást, a FLOW skálázását vagy a motorok tolóerejét.
