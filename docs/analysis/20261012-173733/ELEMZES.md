# BTFL_BLACKBOX_LOG_20261012_173733 — számszerű elemzés

## Eredmény és bizonyítási korlát

Mind az öt felvételben jelentős szögsebesség-követési eltérés jelenik meg. A Pitch PID → QUADX motorparancs előjele a levágásmentes adatokban helyes: nem találtam megfordított szoftveres Pitch-keverésre utaló bizonyítékot. Ez nem bizonyítja a fizikai motorelhelyezést, a tolóerő irányát vagy az IMU helyes szerelését. Nagy gázparancs, felső kimeneti határérintés és kollektív-visszavétel bizonyítható; önmagában elégtelen maximális tolóerő nem. A FLOW engedélyezése és a tényleges FLOW Pitch-offset nem naplózott.

**Lényeges mérési csapda:** `maxthrottle=2100`, miközben `motorOutput=1000,2000`, és a Blackbox bridge minden motorértéket 2000-re korlátoz. Így a 2000-es minták a napló felső levágásának arányát mutatják, nem a 2100-as allokátorhatár elérését. A jelenlegi ESP32 PWM-driver 800–2200 között engedi az analóg parancsot; a 2100-at nem vágja automatikusan 2000-re. A tényleges elektromos pulzust és a saját motorvezérlők válaszát ebből nem mértük meg.

## 1. BBL-ellenőrzés, forrás és módszer

Az eredeti BBL öt fejlécét és minden I/P/S/E keretét önállóan visszafejtette a [reprodukálható elemző](../../../tools/analyze_20261012.py). **21 020 fő adatkeret × 46 eredeti mező = 966 920 érték pontos egyezése** ellenőrzött a CSV-kkel. A lassú S-mezők is egyeznek az első S-kerettől kezdve. Minden CSV első sorában öt S-mező NaN, mert még nincs lassú keret; ez nem adatromlás. Mind az öt rész szabályos End of log eseménnyel zárul, az utolsó után 217 padding bájt van. A fájlhashek, fejlécek, események és teljes mutatók a [metrics.json](metrics.json) fájlban találhatók.

A CSV-k `heading`, `axisSum`, `rcCommands`, `axisError` oszlopai nincsenek az eredeti BBL I-mezőlistájában: az exportáló számított mezői. A követési hibát itt az eredeti `setpoint[i] − gyroADC[i]` mezőkből számoljuk újra (°/s). A headinget nem tekintjük naplózott firmware-attitűdnek. A throttle az `rcCommand[3]` vevőoldali érték; nem tolóerő-százalék. Minden átlag és fő százalék mintaszám-súlyozott. Az idővel súlyozott motorlevágási arányok külön szerepelnek a JSON-ban (baloldali mintatartás, az utolsó mintához nem feltételezünk további időt).

Közös eredeti fejléc: PWM, aszinkron, 416 Hz; minthrottle=1130, maxthrottle=2100; Roll PID=40/0/15, Pitch=35/0/15, Yaw=35/10/0; levelPID=55/0/0; pidsum_limit=660; TPA=10%, töréspont=1650; debug_mode=69. Az exportált bővített PID-tömb további elemei nem új I-erősítések. A firmware fejléc dátuma Oct 8 2026 09:33:33, git-azonosítója 0000000: ez nem hiteles build-azonosító. A jelenlegi forrás és a napló mixer-matematikája között külön numerikus ellenőrzést végeztünk.

## 2. Szakaszok és időalap

Az idő az adott BBL-rész boot utáni ideje, nem a fájlnévből származó falióra. L0 az utótag nélküli CSV, L1…L4 a `(1)`…`(4)` fájl. Az alábbi „vizsgálati ablak” az első throttle≥1500 mintától a disarm előtti utolsó armed mintáig tart; a későbbi gázlevételt is tartalmazza. **Ez reprodukálható szegmentálás, nem bizonyított felszállási idő.** A talajkontaktus, levegőben tartózkodás és ütközés pontos határai nem állapíthatók meg biztosan ebből a naplóból.

| Log | Összes sor | Teljes idő [s] | Armed utolsó minta [s] | Vizsgálati ablak [s] | Ablak sorai |
| --- | --- | --- | --- | --- | --- |
| L0 | 4262 | 6.424030–11.977781 | 11.477807 | 7.909034–11.477807 | 2745 |
| L1 | 3812 | 33.917793–38.940284 | 38.440283 | 35.849028–38.440283 | 1975 |
| L2 | 4133 | 6.924777–12.349782 | 11.849776 | 9.576025–11.849776 | 1732 |
| L3 | 2706 | 16.264780–19.812279 | 19.312271 | 17.408522–19.312271 | 1462 |
| L4 | 6107 | 6.253425–14.164682 | 13.663422 | 8.520922–13.663422 | 3971 |

A kezdettől az ablakig armed alacsony gáz/gázemelés szerepel; disarm után kb. 0,5 s utónaplózás van. Utóbbi nem került bele az ablak statisztikáiba. `flightModeFlags=1048579` az armed szakaszban, 1048578 disarm után: ARM-kapcsoló + ANGLE + AIRMODE kiválasztás, majd ARM nélkül. A bridge kapcsolóállapotot naplóz, ezért a tényleges armed állapothoz a debug bit5-öt használtuk. Egyetlen rate-only összehasonlító szakasz sincs. A BBL disarm eseményeinek kódja 4.

A baroAlt teljes tartományai rendre −57…127, −190…75, −188…26, −167…72, −75…35 cm. Ezek a barométer relatív értékei, nem hiteles talaj feletti magasságok; a légáramlás és a nyomásváltozás is befolyásolhatja őket. Ezért nem jelölünk a baro alapján biztos liftoff- vagy impact-időpontot.

## 3. Throttle és naplózott motorkivezérlés

A vizsgálati ablakban; minden cella minimum / átlag / maximum. M1=motor[0], M2=motor[1], M3=motor[2], M4=motor[3]. Ezek parancsegységek, PWM esetén névleges µs, nem mért motorfordulat vagy teljesítmény.

| Log | Throttle | M1 | M2 | M3 | M4 |
| --- | --- | --- | --- | --- | --- |
| L0 | 1516 / 1971.6 / 2000 | 1463 / 1929.2 / 2000 | 1585 / 1952.0 / 2000 | 1163 / 1977.1 / 2000 | 1130 / 1934.3 / 2000 |
| L1 | 988 / 1727.7 / 2000 | 1130 / 1756.0 / 2000 | 1130 / 1812.7 / 2000 | 1130 / 1821.6 / 2000 | 1130 / 1754.4 / 2000 |
| L2 | 988 / 1597.1 / 1995 | 1130 / 1677.8 / 2000 | 1130 / 1706.4 / 2000 | 1140 / 1762.6 / 2000 | 1130 / 1653.5 / 2000 |
| L3 | 988 / 1677.6 / 1997 | 1130 / 1758.7 / 2000 | 1130 / 1649.7 / 2000 | 1130 / 1792.4 / 2000 | 1130 / 1687.9 / 2000 |
| L4 | 1505 / 1873.0 / 1996 | 1218 / 1861.0 / 2000 | 1338 / 1893.4 / 2000 | 1130 / 1917.6 / 2000 | 1605 / 1915.6 / 2000 |

### 2000-es naplólevágási arány [%], ugyanebben az ablakban

| Log | M1 | M2 | M3 | M4 | Legalább egy | Mind a négy |
| --- | --- | --- | --- | --- | --- | --- |
| L0 | 54.32 | 69.76 | 88.12 | 55.19 | 91.80 | 49.62 |
| L1 | 10.78 | 35.80 | 28.56 | 8.61 | 50.68 | 0.00 |
| L2 | 2.48 | 6.35 | 23.96 | 0.75 | 24.13 | 0.00 |
| L3 | 2.46 | 5.47 | 47.81 | 7.73 | 49.18 | 0.00 |
| L4 | 34.93 | 49.84 | 48.55 | 44.04 | 57.39 | 32.94 |

L0-ban az ablak közel felében mind a négy naplózott motor 2000. Ez **nem jelenti**, hogy a keverő minden motorra ugyanazt küldte: 2000 és 2100 közötti különbségeket a logger eltüntet. Emiatt a levágott négyesből sem valódi motorátlag, sem pontos Pitch/Roll/Yaw-differenciál nem rekonstruálható.

## 4. Szögsebesség-követés

Vizsgálati ablak, °/s. MAE=átlagos abszolút hiba; RMSE=négyzetes középhiba; max|e| a legnagyobb abszolút eltérés. A végső nagy hibák esés/ütközés közben is keletkezhettek, ezért önmagukban nem bizonyítanak kiváltó okot.

| Log | Roll MAE / RMSE / max|e| | Pitch MAE / RMSE / max|e| | Yaw MAE / RMSE / max|e| |
| --- | --- | --- | --- |
| L0 | 33.5 / 62.1 / 501 | 39.6 / 59.4 / 293 | 37.1 / 55.5 / 362 |
| L1 | 53.3 / 73.5 / 294 | 68.7 / 90.3 / 301 | 37.0 / 51.4 / 258 |
| L2 | 38.0 / 63.0 / 395 | 60.8 / 78.2 / 347 | 28.7 / 43.2 / 209 |
| L3 | 184.8 / 284.8 / 783 | 151.2 / 244.7 / 735 | 45.7 / 67.3 / 340 |
| L4 | 53.1 / 73.4 / 387 | 46.2 / 99.6 / 502 | 24.8 / 43.5 / 397 |

L3-ban a legsúlyosabb a Roll/Pitch eltérés. Több felvételben már a végső nagymértékű mozgás előtt látható, hogy a kért és a mért szögsebesség különbözik; a számszerű példákat lásd alább. A pozitív hiba nem önmagában hibás vezérlési előjel: azt jelenti, hogy a kívánt sebesség nagyobb a mértnél.

## 5. Yaw I-tag

| Log | I minimum / átlag / maximum az ablakban | I az ablak végén | Armed minták I=−100 [%] |
| --- | --- | --- | --- |
| L0 | -100 / -53.1 / -3 | -49 | 19.23 |
| L1 | -100 / -55.6 / -9 | -98 | 16.82 |
| L2 | -100 / -56.1 / 1 | -97 | 4.64 |
| L3 | -57 / -23.1 / 2 | -20 | 0.00 |
| L4 | -100 / -22.2 / 9 | -88 | 5.33 |

L0/L1/L2/L4 ismét eléri a −100-as platót. A negatív I pozitív irányú yaw mozgás ellen felhalmozott szabályozói korrekcióval összhangban áll. Ez parancsoldali tartós kompenzációt mutat, de nem azonosít motort, propellert vagy tápellátási hibát. A Roll/Pitch I-tag minden sorban 0, összhangban az I=0 beállításokkal. Mind az öt fájl végén yaw I=0; a post-disarm részekben nincs a következő armig megőrzött nemnulla I-re bizonyíték.

## 6. MOTOR_ALLOCATION

| Mező | Jelentés |
| --- | --- |
| debug[0] | Kért kollektív, normalizált ×1000 |
| debug[1] | Végső kollektív ×1000 |
| debug[2] | Kért tengelykorrekciók max−min tartománya, skálázás előtt ×1000 |
| debug[3] | Közös korrekcióskála ×1000; 1000=nem csökkentett |
| debug[4] | Kollektív eltolás: végső−kért, ×1000 |
| debug[5]/[6] | Alsó/felső határ, itt mindig −1000/+1000 |
| debug[7] | bit0 allokátor; bit1 korrekcióskálázás; bit2 csak kollektíveltolás; bit3 alsó kontaktus; bit4 felső kontaktus; bit5 armed; bit6 új quad allokátor |

Bit0 és bit6 minden sorban 1: az új allokátor futott. A fejléc `mixer_type=LEGACY` Betaflight-kompatibilitási mezője nem bizonyítja, hogy az ESP-FC régi ágát használta. A skálázást és a csak kollektíveltolást külön kell kezelni.

| Log | Kért / végső kollektív átlag | Eltolás átlag / minimum | Max. korrekcióspan | Min. skála | Felső kontaktus [%] | Skálázás [%] |
| --- | --- | --- | --- | --- | --- | --- |
| L0 | 937.7 / 781.8 | -155.9 / -1296 | 2380 | 840 | 89.69 | 0.40 |
| L1 | 462.4 / 385.0 | -77.4 / -600 | 2593 | 771 | 46.28 | 0.15 |
| L2 | 198.8 / 186.0 | -12.8 / -936 | 1928 | 1000 | 13.22 | 0.00 |
| L3 | 363.5 / 248.3 | -115.3 / -1342 | 3048 | 656 | 46.17 | 17.24 |
| L4 | 742.3 / 646.6 | -95.8 / -1076 | 2247 | 890 | 52.83 | 0.45 |

Az 1130…2100-es tartomány középpontja 1615, félterjedelme 485. Az allokátor szerinti **átlagos, naplólevágás előtti** motorparancs `1615 + 0,485×debug[1]`; a kollektív változtatása `0,485×debug[4]` µs. Ez forrásalapú számítás, nem külön mért motoradat. A 2000-es naplóhatár normalizáltan kb. +0,7938; az allokátor felső határa +1.

## 7. Pitch-előjel ellenőrzése

A jelenlegi QUADX Pitch-koefficiensek `[+1,−1,+1,−1]`. Levágásmentes motorokból `P_mix=(M1−M2+M3−M4)/4`. A forrás szerint ennek közelítő értéke `485 × 1,15 × clamp(P+I+D+F,−660,660)/1000 × TPA × debug[3]/1000`. A TPA-becsléshez a naplózott rcCommand throttle-t használtuk; a tényleges TPA-bemenet inputUs, ezért kisebb szűrési/időzítési különbség megengedett. Csak armed, minden motor>1130 és <2000 mintákat ellenőriztünk; az előjelvizsgálat a becsült |P_mix|>10 µs részhalmazon történt.

| Log | Levágásmentes sor | Előjelhez használható sor | Előjel-egyezés [%] | Átlagos absz. eltérés [µs] | Korreláció |
| --- | --- | --- | --- | --- | --- |
| L0 | 671 | 126 | 100.00 | 0.23 | 0.99862 |
| L1 | 1243 | 681 | 100.00 | 0.22 | 0.99979 |
| L2 | 2512 | 2386 | 100.00 | 0.22 | 0.99992 |
| L3 | 864 | 651 | 100.00 | 0.21 | 0.99933 |
| L4 | 2322 | 1466 | 100.00 | 0.21 | 0.99985 |

Ez erős bizonyíték arra, hogy a **szoftver a saját Pitch-szabályozói kimenetét a várt motorpárokra és előjellel keveri**. Nem bizonyítja, hogy a felszerelt motorok ténylegesen ott vannak, úgy forognak és akkora tolóerőt adnak, ahogyan a kód feltételezi. A kívánt Pitch-cél helyessége sem igazolható pusztán ebből.

## 8. Időbélyeges példák

Az alábbi értékek konkrét sorokból származnak. A motorlista sorrendje M1…M4.

| Log, idő [s] | Throttle | Pitch SP / gyro / hiba [°/s] | Pitch P / I / D / F | Motorok | debug[0…4]; flags |
| --- | --- | --- | --- | --- | --- |
| L0 8.800271 | 1997 | 16 / 3 / +13 | 15 / 0 / −1 / 0 | 2000,2000,2000,2000 | 993,949,88,1000,−44; 117 |
| L2 10.199782 | 1731 | −12 / −66 / +54 | 61 / 0 / 6 / 0 | 1870,1838,1881,1766 | 462,462,237,1000,0; 97 |
| L3 18.249768 | 1997 | 20 / −57 / +77 | 86 / 0 / 7 / 0 | 1934,1908,2000,1938 | 992,732,396,1000,−260; 117 |
| L3 18.599778 | 1997 | 159 / −137 / +296 | 332 / 0 / 72 / 0 | 1180,1130,2000,1388 | 994,−341,2129,939,−1335; 123 |
| L4 13.249682 | 1994 | 105 / −3 / +108 | 121 / 0 / −24 / 0 | 1628,1685,2000,1848 | 988,413,972,1000,−575; 117 |
| L4 13.549679 | 1994 | −187 / 219 / −406 | −456 / 0 / 22 / 0 | 1470,2000,1824,2000 | 988,516,1298,1000,−472; 117 |

- **L0 8.800271:** mind a négy loggerérték 2000, de az allokátor korrekcióspanje 88/1000. A számított valódi szoftveres span kb. 42,7 µs, az átlagos parancs 2075,3 µs. A logger tehát korrekció mellett is négy egyforma 2000-et mutat.
- **L2 10.199782:** P_mix=(1870−1838+1881−1766)/4=36,75 µs; a +67 PID-összegből a képlet kb. +36,5 µs-ot ad. A pozitív korrekció a −66 °/s mért sebességet a −12 °/s cél felé próbálja fékezni. Nincs felső határérintés, nincs skálázás.
- **L3 18.249768 → 18.599778:** már az első pontban ellenkező irányú Pitch-sebesség látszik, pozitív P-korrekció mellett. Később a kollektív −1335×0,485=−647,5 µs-nak megfelelően csökken, és a tengelykorrekció 93,9%-ra skálázódik. A teljes ablakban a minimum skála 65,6%. Ez a vezérlési tartomány elfogyására bizonyíték, nem a kiváltó okra.
- **L4 13.549679:** a +219 °/s Pitch-mozgással szemben −187 °/s a cél, és a P-tag −456. A negatív korrekció ténylegesen a negatív Pitch-keverés irányába rendezte át a motorparancsokat. A rendszer korrigálni próbál, de a mozgás még nem követi a célt.

## 9. Tolóerő és FLOW: mi bizonyítható?

| Állítás | Minősítés |
| --- | --- |
| Gyakori magas throttle és felső kimeneti határérintés | Bizonyított a naplóban. |
| Az allokátor korrekcióért cserébe kollektívet vesz vissza | Bizonyított, különösen L3-ban nagy mértékben. |
| Nincs elegendő szabályozási tartalék bizonyos pillanatokban | Bizonyított, debug[3]<1000 és bit1 alapján. |
| A drón maximális tolóereje kisebb a súlyánál | Nem bizonyított: nincs tolóerő-, RPM-, hiteles magasság- vagy akkufeszültség/adat ebben a mezőkészletben. |
| A Pitch-mixer szoftveres előjele fordított | Az ellenőrizhető minták ezt nem támogatják. |
| ANGLE és AIRMODE ki volt választva | Bizonyított a kapcsoló-módmaszkból. |
| flow_hold_enable be volt kapcsolva | Nem naplózott; ebből a BBL-ből nem bizonyítható. |
| A FLOW vezérlő éppen aktív/eligible volt | Nem naplózott. ANGLE kiválasztása önmagában nem elég. |
| A FLOW adott konkrét Pitch-offsetet | Nem naplózott a MOTOR_ALLOCATION módban. |
| A Pitch setpoint nemnulla, tehát FLOW okozza | Nem következik: pilóta, attitűdhiba és esetleges FLOW-hatás nincs szétválasztva. |

A gáz közel a maximumon és a tartós követési hiba indokolja a tolóerőtartalék, motorválasz, táp és mechanika vizsgálatát, de nem különíti el ezeket a szenzor-/szabályozási problémától. A teljesítményhiányt nem szabad pusztán a négy 2000-es loggerértékből kijelenteni. Ezek alapján vak Pitch-előjelcsere vagy PID-emelés nem indokolt.

## 10. Következő célzott lépés

Először tisztázandó a 2100-as beállítás és a 2000-es naplóhatár eltérése: a következő diagnosztikában az allokáció utáni tényleges szoftveres outputUs értékeket levágás nélkül kell látni, és a motorvezérlő által elfogadott pulzustartományt külön igazolni. A FLOW vizsgálatához külön napló szükséges, amely tartalmazza az engedélyezést, eligibility/aktivitást, elutasítási okot, és a valóban hozzáadott Pitch-offsetet. A pontos levegőben töltött szakaszhoz videó–BBL szinkronjel kell. Ez az elemzés nem változtatott firmware-t, beállítást vagy kódot a vezérlésben, és nem történt flash.

## Melléklet: teljes fájlokra számolt mutatók

Az alábbi számok tartalmazzák a kezdeti alacsony gázt és a disarm utáni 0,5 másodpercet is; ezért nem helyettesítik a fenti vizsgálati ablakot.

| Log | Throttle min/átlag/max | M1 min/átlag/max | M2 | M3 | M4 |
| --- | --- | --- | --- | --- | --- |
| L0 | 988 / 1741.1 / 2000 | 1000 / 1657.4 / 2000 | 1000 / 1671.4 / 2000 | 1000 / 1693.1 / 2000 | 1000 / 1662.6 / 2000 |
| L1 | 987 / 1415.1 / 2000 | 1000 / 1491.1 / 2000 | 1000 / 1515.7 / 2000 | 1000 / 1521.6 / 2000 | 1000 / 1476.6 / 2000 |
| L2 | 988 / 1404.9 / 1995 | 1000 / 1498.1 / 2000 | 1000 / 1494.4 / 2000 | 1000 / 1515.0 / 2000 | 1000 / 1453.9 / 2000 |
| L3 | 988 / 1438.6 / 1997 | 1000 / 1518.5 / 2000 | 1000 / 1451.6 / 2000 | 1000 / 1523.0 / 2000 | 1000 / 1458.4 / 2000 |
| L4 | 986 / 1656.4 / 1996 | 1000 / 1628.2 / 2000 | 1000 / 1641.4 / 2000 | 1000 / 1677.8 / 2000 | 1000 / 1669.9 / 2000 |

| Log | M1=2000 [%] | M2 [%] | M3 [%] | M4 [%] | Roll MAE / RMSE | Pitch MAE / RMSE | Yaw MAE / RMSE |
| --- | --- | --- | --- | --- | --- | --- | --- |
| L0 | 34.98 | 44.93 | 56.76 | 35.55 | 30.6 / 60.7 | 31.3 / 50.1 | 28.7 / 46.9 |
| L1 | 5.59 | 18.55 | 14.80 | 4.46 | 33.1 / 53.8 | 47.0 / 68.4 | 20.8 / 37.2 |
| L2 | 1.04 | 2.66 | 10.04 | 0.31 | 28.0 / 44.2 | 44.4 / 57.9 | 13.2 / 28.1 |
| L3 | 1.33 | 2.96 | 25.83 | 4.18 | 150.5 / 237.8 | 92.5 / 180.6 | 27.8 / 50.1 |
| L4 | 22.71 | 32.41 | 31.57 | 28.64 | 56.7 / 96.5 | 46.0 / 96.3 | 32.0 / 77.5 |

A teljes debug minimum/átlag/maximum, a külön armed és throttle≥1500 statisztika a metrics.json-ban; a félmásodperces átlagok `logN-half-second.csv`, a soronkénti származtatott mennyiségek `logN-derived.csv` fájlokban vannak.

### Ellenőrzött forráshelyek

- [Blackbox.cpp](../../../lib/Espfc/src/Blackbox/Blackbox.cpp): updateData, motor 1000…2000 clamp, PID ×1000; updateModeFlags kapcsolómaszk.
- [BlackboxBridge.cpp](../../../lib/Espfc/src/Blackbox/BlackboxBridge.cpp): pidGetPreviousSetpoint, mixerGetThrottle, getMotorOutputHigh.
- [Mixer.cpp](../../../lib/Espfc/src/Output/Mixer.cpp): updateMixer, 1,25/1,15 szorzók, debug[0…7], writeOutput és motorvégpontok.
- [Mixers.h](../../../lib/Espfc/src/Output/Mixers.h): mixesQuadX.
- [Controller.cpp](../../../lib/Espfc/src/Controller.cpp): outerLoop, innerLoop, getTpaFactor.
- [EscDriverEsp32.cpp](../../../lib/EscDriver/src/EscDriverEsp32.cpp): writeAnalogCommand, 800…2200 analóg clamp.
- [blackbox_encoding.c](../../../lib/betaflight/src/blackbox/blackbox_encoding.c) és [blackbox.c](../../../lib/betaflight/src/blackbox/blackbox.c): a független BBL-visszafejtés kódolási és prediktorszabályai.
