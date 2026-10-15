# FLOW_HOLD és motorparancs-diagnosztika

**Az alábbi FLOW_HOLD mezők a korábbi, 1. elrendezést írják le. A jelenlegi
firmware 2. elrendezése és teljes bitkiosztása: [FLOW-HOLD-V2.md](FLOW-HOLD-V2.md).**

A korábbi diagnosztikai feladat változásai a bootkalibrációval együtt fordulnak.
A jelenlegi ág számozása szerint FLOW_HOLD=70, MOTOR_OUTPUT=71; a meglévő
MOTOR_ALLOCATION=69 és az előző módok nem változnak. Ezek nem a korábbi,
visszaállítás előtti ág debug-számai.

## FLOW_HOLD logformátum

```text
set debug_mode FLOW_HOLD
save
```

| Mező | Tartalom | Egység |
|---|---|---|
| debug[0] | Jelzőbitek | egész |
| debug[1] | Nyers UART X | nyers egység |
| debug[2] | Nyers UART Y | nyers egység |
| debug[3] | ANGLE célhoz ténylegesen hozzáadott Roll-offset | fok ×1000 |
| debug[4] | ANGLE célhoz ténylegesen hozzáadott Pitch-offset | fok ×1000 |
| debug[5] | Roll inaktivitási ok | kód |
| debug[6] | Pitch inaktivitási ok | kód |
| debug[7] | Sebességbecslő oka | kód |

Bit0: engedélyezett; 1: roll aktív és ANGLE; 2: pitch aktív és ANGLE;
3: ANGLE; 4: flow valid; 5: IMU valid; 6: kalibrált; 7: VELOCITY_PI;
8: armed; 9: létező controller-snapshot. Aktív tengely nélkül az enabled bit
nem bizonyít korrekciót. Az offset az aktuális controller-iteráció valódi
injektálási pontjáról származik; rate módban nulla. Nem utólag rekonstruált PID-tag.
A float mezők signed16-ra telítődnek; nem véges értékből nulla lesz.

Az okok stabil, diagnosztikai sorszámai:

```text
0 none                     1 disabled
2 disarmed                 3 not_angle
4 receiver_failsafe        5 low_throttle
6 source_stale             7 imu_invalid
8 bias_uncalibrated         9 flow_invalid
10 flow_stale              11 pilot_override
12 zero_gain_or_limit      13 starting
14 waiting_new_flow        15 velocity_invalid
16 velocity_timing_invalid 17 rotation_invalid
18 waiting_velocity_or_gain 19 height_invalid
20 below_deactivate_height 21 below_activate_height
22 activation_dwell        23 not_ready
24 stale_or_calibration    25 height_or_imu_invalid
26 scale_unconfigured      27 flow_timing
28 attitude_or_yaw         29 rotation_unconfigured_or_timing
30 rotation_spike          31 velocity_outlier
32 priming                 255 ismeretlen ok
```

Az X/Y mezők biaslevonás, invertálás és tengelycsere ELŐTTI adatok.
DIRECT előjelút: UART signed little-endian Y → rawY → biasY levonása →
invertY → swapXY → megfelelő tengely deadband/LPF és előjeles gain →
korrekciókorlát → `desiredAngle.y += radians(offset.pitch)`.
Tengelycsere esetén tehát a Pitch forrása az X lehet. A tényleges előjel a mentett
invert/swap/gain beállításoktól függ. A VELOCITY_PI külön sebességbecslési és
PI-útvonal; a DIRECT képletet nem szabad arra alkalmazni.

## Motorparancsok

A korábbi Blackbox mintakód 2000-re vágta a motorértékeket. Az analóg PWM
minták és a fejléc most közös felső határt használnak: max(2000, maxThrottle),
signed16-tartományon belül. Így 2100-as konfiguráció esetén a tényleges 1000–2100
szoftveres parancs a szabványos motor mezőkben marad. A mezőtípus és az encoder
nem változik; a digitális/DShot útvonal sem. Ez nem emeli a mixer kimeneti korlátját.

```text
set debug_mode MOTOR_OUTPUT
save
motor_output_status
```

MOTOR_OUTPUT debug[0..3]: a Mixer::writeOutput által előállított outputUs az
arming/stop kapu UTÁN, M1–M4 sorrendben. debug[4..7]: az ugyanott a motor-driver
write függvényének ténylegesen átadott érték. Nulla: nem történt motor-driver-hívás.
A hívás nem bizonyítja, hogy a driver vagy a fizikai pin kiadta az impulzust.

A `motor_output_status` ESP32-S3-on a driver inicializálásakor eltárolt pin,
protokoll, async, frekvencia, periódus, osztó és impulzus-konverziós paramétereket
olvassa ki. Ez a driver által beállított hardverkonfiguráció leírása, nem élő
regiszter-visszaolvasás vagy oszcilloszkópos mérés. A három szintet külön kell kezelni:
outputUs → driverhívás argumentuma → inicializált PWM-konfiguráció.

## Ellenőrzés

A test_flow_hold teszteli a valódi UART-parserből a Controller ANGLE-célig futó
előjelutat, invert/swap konfigurációkat, aktiválási kapukat, timeoutot,
debug mezőket, biztonságos konverziót, 2100-as motorlogot és a disarmed kimeneti
diagnosztikát. A host motor-driver nélküli teszt nem igazol fizikai PWM-jelet.
Teljes natív suite: 345/345; ESP32-S3 build SUCCESS. Naplók:
`.pio/auto-zero-tests.log`, `.pio/auto-zero-build.log`. Semmi nem lett flashelve.
