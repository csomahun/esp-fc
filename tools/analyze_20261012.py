"""Read-only analysis of the supplied 20261012 log. Requires numpy/pandas.

The deliberately strict BBL decoder supports only encodings present in this
capture. It fails on unknown frames; it never scans past malformed binary data.
Its complete main-frame output is compared with the independently supplied CSVs.
"""
import csv
import hashlib
import json
import re
from pathlib import Path
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path(r'C:\Users\CSOMA-TLAPTOP\Downloads')
STEM = 'BTFL_BLACKBOX_LOG_20261012_173733.BBL'
OUT = ROOT / 'docs/analysis/20261012-173733'


class Reader:
    def __init__(self, data):
        self.data, self.p = data, 0

    def byte(self):
        x = self.data[self.p]
        self.p += 1
        return x

    def uv(self):
        v = shift = 0
        while True:
            b = self.byte()
            v |= (b & 127) << shift
            if b < 128:
                return v
            shift += 7
            assert shift < 35

    def sv(self):
        v = self.uv()
        return (v >> 1) ^ -(v & 1)

    @staticmethod
    def signed(v, n):
        return (v & ((1 << n) - 1)) - ((1 << n) if v & (1 << (n - 1)) else 0)

    def tag3(self):
        b = self.byte()
        mode = b >> 6
        if mode == 0:
            return [self.signed(b >> k, 2) for k in [4, 2, 0]]
        if mode == 1:
            c = self.byte()
            return [self.signed(b, 4), self.signed(c >> 4, 4), self.signed(c, 4)]
        if mode == 2:
            return [self.signed(b, 6), self.signed(self.byte(), 8), self.signed(self.byte(), 8)]
        result = []
        for i in range(3):
            n = ((b >> (2*i)) & 3) + 1
            v = sum(self.byte() << (8*j) for j in range(n))
            result.append(self.signed(v, n*8))
        return result

    def tag4(self):
        tag = self.byte()
        nibs = []
        result = []
        for i in range(4):
            bits = [0, 4, 8, 16][(tag >> (2*i)) & 3]
            v = 0
            for _ in range(bits//4):
                if not nibs:
                    b = self.byte()
                    nibs = [b >> 4, b & 15]
                v = (v << 4) | nibs.pop(0)
            result.append(self.signed(v, bits) if bits else 0)
        return result

    def fields(self, enc):
        result = []
        while len(result) < len(enc):
            i = len(result)
            e = enc[i]
            if e == 0:
                result.append(self.sv())
            elif e == 1:
                result.append(self.uv())
            elif e == 9:
                result.append(0)
            elif e == 7:
                assert enc[i:i+3] == [7]*3
                result.extend(self.tag3())
            elif e == 8:
                assert enc[i:i+4] == [8]*4
                result.extend(self.tag4())
            elif e == 6:
                n = 1
                while i+n < len(enc) and enc[i+n] == 6 and n < 8:
                    n += 1
                tag = self.byte() if n > 1 else 1
                result.extend(self.sv() if tag & (1 << j) else 0 for j in range(n))
            else:
                raise ValueError(e)
        return result


def decode(data):
    r = Reader(data)
    h = {}
    while data[r.p:r.p+2] == b'H ':
        end = data.index(b'\n', r.p)
        key, value = data[r.p+2:end].decode('ascii').split(':', 1)
        h[key] = value
        r.p = end+1
    header_end = r.p
    enc = {t: list(map(int, h[f'Field {t} encoding'].split(','))) for t in 'IPS'}
    pred = {t: list(map(int, h[f'Field {t} predictor'].split(','))) for t in 'IPS'}
    rows, events, counts = [], [], {'I': 0, 'P': 0, 'S': 0, 'E': 0}
    prev = prev2 = None
    slow = [0]*5
    ended = False
    while r.p < len(data):
        pos = r.p
        t = chr(r.byte())
        if t == 'E':
            event = r.byte()
            if event in (0, 15):
                v = [r.uv()]
            elif event in (14, 30):
                v = [r.uv(), r.uv()]
            elif event == 255:
                end = data.index(b'\0', r.p)
                v = [data[r.p:end].decode('ascii')]
                r.p = end+1
                ended = True
            else:
                raise ValueError(('event', event, pos))
            events.append({'offset': pos, 'type': event, 'values': v,
                           'previous_main_time_us': prev[1] if prev else None})
            counts[t] += 1
            if ended:
                break
            continue
        assert t in enc, (pos, t)
        v = r.fields(enc[t])
        for i, p in enumerate(pred[t]):
            if p == 0:
                pass
            elif p == 1:
                v[i] += prev[i]
            elif p == 2:
                v[i] += 2*prev[i]-prev2[i]
            elif p == 3:
                v[i] += int((prev[i]+prev2[i])/2)
            elif p == 5:
                v[i] += v[42]
            elif p == 6:
                v[i] = prev[i]+1
            elif p == 11:
                v[i] += int(h['motorOutput'].split(',')[0])
            else:
                raise ValueError(('predictor', p))
        counts[t] += 1
        if t == 'S':
            slow = v
        else:
            rows.append(v + slow)
            if t == 'I':
                prev2 = v
            else:
                prev2 = prev
            prev = v
    assert ended, 'No end event'
    trailing = data[r.p:]
    assert all(b in (0, 255) for b in trailing), ('nonpadding trailing', trailing[:30])
    return h, rows, {'frames': counts, 'events': events, 'header_bytes': header_end,
                     'decoded_bytes': r.p, 'padding_bytes': len(trailing)}


def stats(a):
    a = np.asarray(a, dtype=float)
    return dict(min=float(a.min()), mean=float(a.mean()), max=float(a.max()))


def runs(mask, df):
    a = np.asarray(mask, dtype=bool)
    ix = np.flatnonzero(np.diff(np.r_[False, a, False]))
    return [{'start_s': float(df.time.iloc[x]/1e6),
             'end_s': float(df.time.iloc[y-1]/1e6), 'rows': int(y-x)} for x,y in zip(ix[::2], ix[1::2])]


def summarize(df):
    m = df[[f'motor[{i}]' for i in range(4)]].to_numpy()
    flags = df['debug[7]'].to_numpy(dtype=int)
    errors = df[[f'setpoint[{i}]' for i in range(3)]].to_numpy()-df[[f'gyroADC[{i}]' for i in range(3)]].to_numpy()
    weights = np.r_[np.diff(df.time.to_numpy())/1e6, 0]
    sat = m == 2000
    return {
        'rows': len(df), 'time_s': [float(df.time.iloc[0]/1e6), float(df.time.iloc[-1]/1e6)],
        'throttle': stats(df['rcCommand[3]']), 'setpoint_throttle': stats(df['setpoint[3]']),
        'motors': [stats(m[:,i]) for i in range(4)],
        'sat2000_row_pct': (sat.mean(axis=0)*100).tolist(),
        'sat2000_time_pct': ((sat*weights[:,None]).sum(axis=0)/weights.sum()*100).tolist(),
        'any2000_row_pct': float(sat.any(axis=1).mean()*100),
        'all2000_row_pct': float(sat.all(axis=1).mean()*100),
        'errors': [{**stats(errors[:,i]), 'mae':float(np.abs(errors[:,i]).mean()),
                    'rmse':float(np.sqrt((errors[:,i]**2).mean())),
                    'p95_abs':float(np.quantile(np.abs(errors[:,i]),.95))} for i in range(3)],
        'setpoint': [stats(df[f'setpoint[{i}]']) for i in range(3)],
        'gyro': [stats(df[f'gyroADC[{i}]']) for i in range(3)],
        'yaw_i': {**stats(df['axisI[2]']), 'first': int(df['axisI[2]'].iloc[0]), 'last': int(df['axisI[2]'].iloc[-1])},
        'debug': [stats(df[f'debug[{i}]']) for i in range(8)],
        'debug_bits_pct': [float(((flags & (1<<i)) != 0).mean()*100) for i in range(7)],
        'mode_counts': {str(k): int(v) for k,v in df.flightModeFlags.value_counts().items()},
        'baro_cm': stats(df.baroAlt), 'dt_us':stats(np.diff(df.time)),
    }


def write_report(results):
    logs = results['logs']
    parts = []
    def put(s=''):
        parts.append(s)
    def table(headers, rows):
        put('| '+' | '.join(headers)+' |')
        put('| '+' | '.join(['---']*len(headers))+' |')
        for row in rows:
            put('| '+' | '.join(map(str,row))+' |')
        put()
    def f(v):
        return f'{v:.2f}'
    def triple(s):
        return f"{s['min']:.0f} / {s['mean']:.1f} / {s['max']:.0f}"
    put('# BTFL_BLACKBOX_LOG_20261012_173733 — számszerű elemzés\n')
    put('## Eredmény és bizonyítási korlát\n')
    put('Mind az öt felvételben jelentős szögsebesség-követési eltérés jelenik meg. '
        'A Pitch PID → QUADX motorparancs előjele a levágásmentes adatokban helyes: '
        'nem találtam megfordított szoftveres Pitch-keverésre utaló bizonyítékot. '
        'Ez nem bizonyítja a fizikai motorelhelyezést, a tolóerő irányát vagy az IMU helyes szerelését. '
        'Nagy gázparancs, felső kimeneti határérintés és kollektív-visszavétel bizonyítható; '
        'önmagában elégtelen maximális tolóerő nem. A FLOW engedélyezése és a tényleges FLOW Pitch-offset nem naplózott.\n')
    put('**Lényeges mérési csapda:** `maxthrottle=2100`, miközben `motorOutput=1000,2000`, '
        'és a Blackbox bridge minden motorértéket 2000-re korlátoz. Így a 2000-es minták '
        'a napló felső levágásának arányát mutatják, nem a 2100-as allokátorhatár elérését. '
        'A jelenlegi ESP32 PWM-driver 800–2200 között engedi az analóg parancsot; a 2100-at '
        'nem vágja automatikusan 2000-re. A tényleges elektromos pulzust és a saját motorvezérlők '
        'válaszát ebből nem mértük meg.\n')
    put('## 1. BBL-ellenőrzés, forrás és módszer\n')
    put('Az eredeti BBL öt fejlécét és minden I/P/S/E keretét önállóan visszafejtette '
        'a [reprodukálható elemző](../../../tools/analyze_20261012.py). '
        '**21 020 fő adatkeret × 46 eredeti mező = 966 920 érték pontos egyezése** '
        'ellenőrzött a CSV-kkel. A lassú S-mezők is egyeznek az első S-kerettől kezdve. '
        'Minden CSV első sorában öt S-mező NaN, mert még nincs lassú keret; ez nem adatromlás. '
        'Mind az öt rész szabályos End of log eseménnyel zárul, az utolsó után 217 padding bájt van. '
        'A fájlhashek, fejlécek, események és teljes mutatók a [metrics.json](metrics.json) fájlban találhatók.\n')
    put('A CSV-k `heading`, `axisSum`, `rcCommands`, `axisError` oszlopai nincsenek az eredeti '
        'BBL I-mezőlistájában: az exportáló számított mezői. A követési hibát itt az eredeti '
        '`setpoint[i] − gyroADC[i]` mezőkből számoljuk újra (°/s). A headinget nem tekintjük '
        'naplózott firmware-attitűdnek. A throttle az `rcCommand[3]` vevőoldali érték; '
        'nem tolóerő-százalék. Minden átlag és fő százalék mintaszám-súlyozott. '
        'Az idővel súlyozott motorlevágási arányok külön szerepelnek a JSON-ban '
        '(baloldali mintatartás, az utolsó mintához nem feltételezünk további időt).\n')
    put('Közös eredeti fejléc: PWM, aszinkron, 416 Hz; minthrottle=1130, maxthrottle=2100; '
        'Roll PID=40/0/15, Pitch=35/0/15, Yaw=35/10/0; levelPID=55/0/0; '
        'pidsum_limit=660; TPA=10%, töréspont=1650; debug_mode=69. '
        'Az exportált bővített PID-tömb további elemei nem új I-erősítések. '
        'A firmware fejléc dátuma Oct 8 2026 09:33:33, git-azonosítója 0000000: '
        'ez nem hiteles build-azonosító. A jelenlegi forrás és a napló mixer-matematikája '
        'között külön numerikus ellenőrzést végeztünk.\n')
    put('## 2. Szakaszok és időalap\n')
    put('Az idő az adott BBL-rész boot utáni ideje, nem a fájlnévből származó falióra. '
        'L0 az utótag nélküli CSV, L1…L4 a `(1)`…`(4)` fájl. '
        'Az alábbi „vizsgálati ablak” az első throttle≥1500 mintától a disarm előtti '
        'utolsó armed mintáig tart; a későbbi gázlevételt is tartalmazza. '
        '**Ez reprodukálható szegmentálás, nem bizonyított felszállási idő.** '
        'A talajkontaktus, levegőben tartózkodás és ütközés pontos határai nem állapíthatók meg '
        'biztosan ebből a naplóból.\n')
    table(['Log','Összes sor','Teljes idő [s]','Armed utolsó minta [s]','Vizsgálati ablak [s]','Ablak sorai'],[
        [f'L{x["id"]}',x['full']['rows'],f"{x['full']['time_s'][0]:.6f}–{x['full']['time_s'][1]:.6f}",
         f"{x['armed']['time_s'][1]:.6f}",f"{x['powered']['time_s'][0]:.6f}–{x['powered']['time_s'][1]:.6f}",x['powered']['rows']] for x in logs])
    put('A kezdettől az ablakig armed alacsony gáz/gázemelés szerepel; disarm után kb. 0,5 s '
        'utónaplózás van. Utóbbi nem került bele az ablak statisztikáiba. '
        '`flightModeFlags=1048579` az armed szakaszban, 1048578 disarm után: '
        'ARM-kapcsoló + ANGLE + AIRMODE kiválasztás, majd ARM nélkül. A bridge kapcsolóállapotot '
        'naplóz, ezért a tényleges armed állapothoz a debug bit5-öt használtuk. '
        'Egyetlen rate-only összehasonlító szakasz sincs. A BBL disarm eseményeinek kódja 4.\n')
    put('A baroAlt teljes tartományai rendre −57…127, −190…75, −188…26, −167…72, '
        '−75…35 cm. Ezek a barométer relatív értékei, nem hiteles talaj feletti magasságok; '
        'a légáramlás és a nyomásváltozás is befolyásolhatja őket. Ezért nem jelölünk '
        'a baro alapján biztos liftoff- vagy impact-időpontot.\n')
    put('## 3. Throttle és naplózott motorkivezérlés\n')
    put('A vizsgálati ablakban; minden cella minimum / átlag / maximum. '
        'M1=motor[0], M2=motor[1], M3=motor[2], M4=motor[3]. Ezek parancsegységek, '
        'PWM esetén névleges µs, nem mért motorfordulat vagy teljesítmény.\n')
    table(['Log','Throttle','M1','M2','M3','M4'],[
        [f'L{x["id"]}',triple(x['powered']['throttle'])]+[triple(v) for v in x['powered']['motors']] for x in logs])
    put('### 2000-es naplólevágási arány [%], ugyanebben az ablakban\n')
    table(['Log','M1','M2','M3','M4','Legalább egy','Mind a négy'],[
        [f'L{x["id"]}']+[f(v) for v in x['powered']['sat2000_row_pct']]+[f(x['powered']['any2000_row_pct']),f(x['powered']['all2000_row_pct'])] for x in logs])
    put('L0-ban az ablak közel felében mind a négy naplózott motor 2000. Ez **nem jelenti**, '
        'hogy a keverő minden motorra ugyanazt küldte: 2000 és 2100 közötti különbségeket '
        'a logger eltüntet. Emiatt a levágott négyesből sem valódi motorátlag, sem pontos '
        'Pitch/Roll/Yaw-differenciál nem rekonstruálható.\n')
    put('## 4. Szögsebesség-követés\n')
    put('Vizsgálati ablak, °/s. MAE=átlagos abszolút hiba; RMSE=négyzetes középhiba; '
        'max|e| a legnagyobb abszolút eltérés. A végső nagy hibák esés/ütközés közben is '
        'keletkezhettek, ezért önmagukban nem bizonyítanak kiváltó okot.\n')
    table(['Log','Roll MAE / RMSE / max|e|','Pitch MAE / RMSE / max|e|','Yaw MAE / RMSE / max|e|'],[
        [f'L{x["id"]}']+[f"{v['mae']:.1f} / {v['rmse']:.1f} / {max(abs(v['min']),abs(v['max'])):.0f}" for v in x['powered']['errors']] for x in logs])
    put('L3-ban a legsúlyosabb a Roll/Pitch eltérés. Több felvételben már a végső '
        'nagymértékű mozgás előtt látható, hogy a kért és a mért szögsebesség különbözik; '
        'a számszerű példákat lásd alább. A pozitív hiba nem önmagában hibás vezérlési '
        'előjel: azt jelenti, hogy a kívánt sebesség nagyobb a mértnél.\n')
    put('## 5. Yaw I-tag\n')
    table(['Log','I minimum / átlag / maximum az ablakban','I az ablak végén','Armed minták I=−100 [%]'],[
        [f'L{x["id"]}',triple(x['powered']['yaw_i']),x['powered']['yaw_i']['last'],f(x['yaw_i_at_minus100_armed_pct'])] for x in logs])
    put('L0/L1/L2/L4 ismét eléri a −100-as platót. A negatív I pozitív irányú yaw '
        'mozgás ellen felhalmozott szabályozói korrekcióval összhangban áll. Ez '
        'parancsoldali tartós kompenzációt mutat, de nem azonosít motort, propellert '
        'vagy tápellátási hibát. A Roll/Pitch I-tag minden sorban 0, összhangban '
        'az I=0 beállításokkal. Mind az öt fájl végén yaw I=0; a post-disarm '
        'részekben nincs a következő armig megőrzött nemnulla I-re bizonyíték.\n')
    put('## 6. MOTOR_ALLOCATION\n')
    table(['Mező','Jelentés'],[
        ['debug[0]','Kért kollektív, normalizált ×1000'],['debug[1]','Végső kollektív ×1000'],
        ['debug[2]','Kért tengelykorrekciók max−min tartománya, skálázás előtt ×1000'],
        ['debug[3]','Közös korrekcióskála ×1000; 1000=nem csökkentett'],
        ['debug[4]','Kollektív eltolás: végső−kért, ×1000'],['debug[5]/[6]','Alsó/felső határ, itt mindig −1000/+1000'],
        ['debug[7]','bit0 allokátor; bit1 korrekcióskálázás; bit2 csak kollektíveltolás; bit3 alsó kontaktus; bit4 felső kontaktus; bit5 armed; bit6 új quad allokátor']])
    put('Bit0 és bit6 minden sorban 1: az új allokátor futott. A fejléc `mixer_type=LEGACY` '
        'Betaflight-kompatibilitási mezője nem bizonyítja, hogy az ESP-FC régi ágát '
        'használta. A skálázást és a csak kollektíveltolást külön kell kezelni.\n')
    table(['Log','Kért / végső kollektív átlag','Eltolás átlag / minimum','Max. korrekcióspan','Min. skála','Felső kontaktus [%]','Skálázás [%]'],[
        [f'L{x["id"]}',f"{x['powered']['debug'][0]['mean']:.1f} / {x['powered']['debug'][1]['mean']:.1f}",
         f"{x['powered']['debug'][4]['mean']:.1f} / {x['powered']['debug'][4]['min']:.0f}",
         f"{x['powered']['debug'][2]['max']:.0f}",f"{x['powered']['debug'][3]['min']:.0f}",
         f(x['powered']['debug_bits_pct'][4]),f(x['powered']['debug_bits_pct'][1])] for x in logs])
    put('Az 1130…2100-es tartomány középpontja 1615, félterjedelme 485. '
        'Az allokátor szerinti **átlagos, naplólevágás előtti** motorparancs '
        '`1615 + 0,485×debug[1]`; a kollektív változtatása `0,485×debug[4]` µs. '
        'Ez forrásalapú számítás, nem külön mért motoradat. A 2000-es naplóhatár '
        'normalizáltan kb. +0,7938; az allokátor felső határa +1.\n')
    put('## 7. Pitch-előjel ellenőrzése\n')
    put('A jelenlegi QUADX Pitch-koefficiensek `[+1,−1,+1,−1]`. Levágásmentes motorokból '
        '`P_mix=(M1−M2+M3−M4)/4`. A forrás szerint ennek közelítő értéke '
        '`485 × 1,15 × clamp(P+I+D+F,−660,660)/1000 × TPA × debug[3]/1000`. '
        'A TPA-becsléshez a naplózott rcCommand throttle-t használtuk; a tényleges '
        'TPA-bemenet inputUs, ezért kisebb szűrési/időzítési különbség megengedett. '
        'Csak armed, minden motor>1130 és <2000 mintákat ellenőriztünk; '
        'az előjelvizsgálat a becsült |P_mix|>10 µs részhalmazon történt.\n')
    table(['Log','Levágásmentes sor','Előjelhez használható sor','Előjel-egyezés [%]','Átlagos absz. eltérés [µs]','Korreláció'],[
        [f'L{x["id"]}',x['pitch_mixer_check']['uncensored_rows'],x['pitch_mixer_check']['sign_rows_gt10us'],
         f(x['pitch_mixer_check']['sign_agreement_pct']),f(x['pitch_mixer_check']['mae_us']),f"{x['pitch_mixer_check']['correlation']:.5f}"] for x in logs])
    put('Ez erős bizonyíték arra, hogy a **szoftver a saját Pitch-szabályozói kimenetét '
        'a várt motorpárokra és előjellel keveri**. Nem bizonyítja, hogy a felszerelt '
        'motorok ténylegesen ott vannak, úgy forognak és akkora tolóerőt adnak, ahogyan '
        'a kód feltételezi. A kívánt Pitch-cél helyessége sem igazolható pusztán ebből.\n')
    put('## 8. Időbélyeges példák\n')
    put('Az alábbi értékek konkrét sorokból származnak. A motorlista sorrendje M1…M4.\n')
    table(['Log, idő [s]','Throttle','Pitch SP / gyro / hiba [°/s]','Pitch P / I / D / F','Motorok','debug[0…4]; flags'],[
        ['L0 8.800271','1997','16 / 3 / +13','15 / 0 / −1 / 0','2000,2000,2000,2000','993,949,88,1000,−44; 117'],
        ['L2 10.199782','1731','−12 / −66 / +54','61 / 0 / 6 / 0','1870,1838,1881,1766','462,462,237,1000,0; 97'],
        ['L3 18.249768','1997','20 / −57 / +77','86 / 0 / 7 / 0','1934,1908,2000,1938','992,732,396,1000,−260; 117'],
        ['L3 18.599778','1997','159 / −137 / +296','332 / 0 / 72 / 0','1180,1130,2000,1388','994,−341,2129,939,−1335; 123'],
        ['L4 13.249682','1994','105 / −3 / +108','121 / 0 / −24 / 0','1628,1685,2000,1848','988,413,972,1000,−575; 117'],
        ['L4 13.549679','1994','−187 / 219 / −406','−456 / 0 / 22 / 0','1470,2000,1824,2000','988,516,1298,1000,−472; 117']])
    put('- **L0 8.800271:** mind a négy loggerérték 2000, de az allokátor korrekcióspanje '
        '88/1000. A számított valódi szoftveres span kb. 42,7 µs, az átlagos parancs '
        '2075,3 µs. A logger tehát korrekció mellett is négy egyforma 2000-et mutat.\n'
        '- **L2 10.199782:** P_mix=(1870−1838+1881−1766)/4=36,75 µs; '
        'a +67 PID-összegből a képlet kb. +36,5 µs-ot ad. A pozitív korrekció '
        'a −66 °/s mért sebességet a −12 °/s cél felé próbálja fékezni. '
        'Nincs felső határérintés, nincs skálázás.\n'
        '- **L3 18.249768 → 18.599778:** már az első pontban ellenkező irányú '
        'Pitch-sebesség látszik, pozitív P-korrekció mellett. Később a kollektív '
        '−1335×0,485=−647,5 µs-nak megfelelően csökken, és a tengelykorrekció '
        '93,9%-ra skálázódik. A teljes ablakban a minimum skála 65,6%. '
        'Ez a vezérlési tartomány elfogyására bizonyíték, nem a kiváltó okra.\n'
        '- **L4 13.549679:** a +219 °/s Pitch-mozgással szemben −187 °/s a cél, '
        'és a P-tag −456. A negatív korrekció ténylegesen a negatív Pitch-keverés '
        'irányába rendezte át a motorparancsokat. A rendszer korrigálni próbál, '
        'de a mozgás még nem követi a célt.\n')
    put('## 9. Tolóerő és FLOW: mi bizonyítható?\n')
    table(['Állítás','Minősítés'],[
        ['Gyakori magas throttle és felső kimeneti határérintés','Bizonyított a naplóban.'],
        ['Az allokátor korrekcióért cserébe kollektívet vesz vissza','Bizonyított, különösen L3-ban nagy mértékben.'],
        ['Nincs elegendő szabályozási tartalék bizonyos pillanatokban','Bizonyított, debug[3]<1000 és bit1 alapján.'],
        ['A drón maximális tolóereje kisebb a súlyánál','Nem bizonyított: nincs tolóerő-, RPM-, hiteles magasság- vagy akkufeszültség/adat ebben a mezőkészletben.'],
        ['A Pitch-mixer szoftveres előjele fordított','Az ellenőrizhető minták ezt nem támogatják.'],
        ['ANGLE és AIRMODE ki volt választva','Bizonyított a kapcsoló-módmaszkból.'],
        ['flow_hold_enable be volt kapcsolva','Nem naplózott; ebből a BBL-ből nem bizonyítható.'],
        ['A FLOW vezérlő éppen aktív/eligible volt','Nem naplózott. ANGLE kiválasztása önmagában nem elég.'],
        ['A FLOW adott konkrét Pitch-offsetet','Nem naplózott a MOTOR_ALLOCATION módban.'],
        ['A Pitch setpoint nemnulla, tehát FLOW okozza','Nem következik: pilóta, attitűdhiba és esetleges FLOW-hatás nincs szétválasztva.']])
    put('A gáz közel a maximumon és a tartós követési hiba indokolja a tolóerőtartalék, '
        'motorválasz, táp és mechanika vizsgálatát, de nem különíti el ezeket '
        'a szenzor-/szabályozási problémától. A teljesítményhiányt nem szabad '
        'pusztán a négy 2000-es loggerértékből kijelenteni. '
        'Ezek alapján vak Pitch-előjelcsere vagy PID-emelés nem indokolt.\n')
    put('## 10. Következő célzott lépés\n')
    put('Először tisztázandó a 2100-as beállítás és a 2000-es naplóhatár eltérése: '
        'a következő diagnosztikában az allokáció utáni tényleges szoftveres outputUs '
        'értékeket levágás nélkül kell látni, és a motorvezérlő által elfogadott '
        'pulzustartományt külön igazolni. A FLOW vizsgálatához külön napló szükséges, '
        'amely tartalmazza az engedélyezést, eligibility/aktivitást, elutasítási okot, '
        'és a valóban hozzáadott Pitch-offsetet. A pontos levegőben töltött szakaszhoz '
        'videó–BBL szinkronjel kell. Ez az elemzés nem változtatott firmware-t, '
        'beállítást vagy kódot a vezérlésben, és nem történt flash.\n')
    put('## Melléklet: teljes fájlokra számolt mutatók\n')
    put('Az alábbi számok tartalmazzák a kezdeti alacsony gázt és a disarm utáni '
        '0,5 másodpercet is; ezért nem helyettesítik a fenti vizsgálati ablakot.\n')
    table(['Log','Throttle min/átlag/max','M1 min/átlag/max','M2','M3','M4'],[
        [f'L{x["id"]}',triple(x['full']['throttle'])]+[triple(v) for v in x['full']['motors']] for x in logs])
    table(['Log','M1=2000 [%]','M2 [%]','M3 [%]','M4 [%]','Roll MAE / RMSE','Pitch MAE / RMSE','Yaw MAE / RMSE'],[
        [f'L{x["id"]}']+[f(v) for v in x['full']['sat2000_row_pct']]+[f"{v['mae']:.1f} / {v['rmse']:.1f}" for v in x['full']['errors']] for x in logs])
    put('A teljes debug minimum/átlag/maximum, a külön armed és throttle≥1500 '
        'statisztika a metrics.json-ban; a félmásodperces átlagok `logN-half-second.csv`, '
        'a soronkénti származtatott mennyiségek `logN-derived.csv` fájlokban vannak.\n')
    put('### Ellenőrzött forráshelyek\n')
    put('- [Blackbox.cpp](../../../lib/Espfc/src/Blackbox/Blackbox.cpp): updateData, '
        'motor 1000…2000 clamp, PID ×1000; updateModeFlags kapcsolómaszk.\n'
        '- [BlackboxBridge.cpp](../../../lib/Espfc/src/Blackbox/BlackboxBridge.cpp): '
        'pidGetPreviousSetpoint, mixerGetThrottle, getMotorOutputHigh.\n'
        '- [Mixer.cpp](../../../lib/Espfc/src/Output/Mixer.cpp): updateMixer, '
        '1,25/1,15 szorzók, debug[0…7], writeOutput és motorvégpontok.\n'
        '- [Mixers.h](../../../lib/Espfc/src/Output/Mixers.h): mixesQuadX.\n'
        '- [Controller.cpp](../../../lib/Espfc/src/Controller.cpp): outerLoop, innerLoop, '
        'getTpaFactor.\n'
        '- [EscDriverEsp32.cpp](../../../lib/EscDriver/src/EscDriverEsp32.cpp): '
        'writeAnalogCommand, 800…2200 analóg clamp.\n'
        '- [blackbox_encoding.c](../../../lib/betaflight/src/blackbox/blackbox_encoding.c) '
        'és [blackbox.c](../../../lib/betaflight/src/blackbox/blackbox.c): a független '
        'BBL-visszafejtés kódolási és prediktorszabályai.\n')
    (OUT/'ELEMZES.md').write_text('\n'.join(parts),encoding='utf-8')


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    original = SOURCE/STEM
    data = original.read_bytes()
    starts = [m.start() for m in re.finditer(b'H Product:', data)] + [len(data)]
    results = {'bbl': {'file':str(original), 'sha256':hashlib.sha256(data).hexdigest(), 'bytes':len(data)}, 'logs': []}
    for n,(start,end) in enumerate(zip(starts, starts[1:])):
        file = SOURCE/(STEM + (f' ({n})' if n else '') + '.csv')
        lines = list(csv.reader(file.open(encoding='utf-8-sig', newline='')))
        hi = next(i for i,row in enumerate(lines) if row and row[0]=='loopIteration')
        df = pd.DataFrame(lines[hi+1:], columns=lines[hi]).replace('NaN',np.nan).apply(pd.to_numeric)
        h, raw, audit = decode(data[start:end])
        names = h['Field I name'].split(',') + h['Field S name'].split(',')
        arr = np.asarray(raw)
        assert arr.shape == df[names].shape, (n,arr.shape,df[names].shape)
        mismatch = np.argwhere(arr != df[names].to_numpy())
        audit['csv_mismatch_cells'] = len(mismatch)
        audit['csv_mismatch_examples'] = [(int(i),names[j],int(arr[i,j]),
            None if pd.isna(df[names[j]].iloc[i]) else float(df[names[j]].iloc[i])) for i,j in mismatch[:10]]
        # Slow-frame export can associate the following S with an earlier I;
        # all main-frame values must nevertheless match exactly.
        assert np.array_equal(arr[:,:46],df[names[:46]].to_numpy()), audit
        slow_csv = df[names[46:]].to_numpy()
        known = np.isfinite(slow_csv)
        assert np.array_equal(arr[:,46:][known],slow_csv[known]), audit
        audit['main_cells_verified'] = int(len(df)*46)
        audit['known_slow_cells_verified'] = int(known.sum())
        (OUT/f'log{n}-bbl-header.json').write_text(json.dumps(h,indent=2),encoding='utf-8')
        res = {'id':n, 'csv':file.name, 'sha256':hashlib.sha256(file.read_bytes()).hexdigest(),
               'bbl_offset':start, 'audit':audit, 'metadata':dict(lines[:hi]), 'full':summarize(df)}
        armed = (df['debug[7]'].astype(int) & 32) != 0
        res['armed'] = summarize(df[armed])
        res['armed_runs'] = runs(armed,df)
        mask = (df['rcCommand[3]'] >= 1500) & armed
        res['throttle_ge1500_runs'] = runs(mask,df)
        if mask.any():
            # Statistics over selected rows; dt statistics omitted here because
            # separated high-throttle windows are not contiguous in time.
            s = summarize(df[mask])
            s.pop('dt_us'); s.pop('sat2000_time_pct')
            res['throttle_ge1500'] = s
        # A continuous powered examination window, from first >=1500 to disarm.
        if mask.any():
            powered = armed & (df.time >= df.loc[mask,'time'].iloc[0])
            res['powered'] = summarize(df[powered])
            res['powered_start_relative_s'] = float((df.loc[powered,'time'].iloc[0]-df.time.iloc[0])/1e6)
        res['yaw_i_at_minus100_armed_pct'] = float((df.loc[armed,'axisI[2]']==-100).mean()*100)
        res['pid_i_roll_pitch_unique'] = [df[f'axisI[{i}]'].unique().tolist() for i in range(2)]
        # Compare inverse QUADX pitch mixing only where logging has not clipped
        # any motor, and none is at the lower endpoint / disarmed value.
        motors = df[[f'motor[{i}]' for i in range(4)]].to_numpy()
        clean = armed & (motors.max(axis=1)<2000) & (motors.min(axis=1)>1130)
        actual_pitch = (motors[:,0]-motors[:,1]+motors[:,2]-motors[:,3])/4
        pid_sum = sum(df[f'axis{k}[1]'] for k in 'PIDF')
        # inputUs is not logged; use logged inputBuffer throttle as a TPA proxy.
        tpa = 1 - np.clip((df['rcCommand[3]']-1650)/350,0,1)*.10
        predicted_pitch = np.clip(pid_sum,-660,660)/1000*1.15*tpa*485*df['debug[3]']/1000
        valid = clean & (np.abs(predicted_pitch)>10)
        res['pitch_mixer_check'] = {'uncensored_rows':int(clean.sum()),'sign_rows_gt10us':int(valid.sum()),
            'sign_agreement_pct':float((np.sign(predicted_pitch[valid])==np.sign(actual_pitch[valid])).mean()*100),
            'mae_us':float(np.abs(predicted_pitch[clean]-actual_pitch[clean]).mean()),
            'correlation':float(np.corrcoef(predicted_pitch[clean],actual_pitch[clean])[0,1])}
        # Full per-row derived values remain available without reconstructing
        # unlogged individual commands above 2000.
        derived = df[['loopIteration','time','rcCommand[3]']].copy()
        derived['armed'] = armed
        derived['collective_requested_equivalent_us'] = 1615 + .485*df['debug[0]']
        derived['collective_final_equivalent_us'] = 1615 + .485*df['debug[1]']
        derived['collective_shift_equivalent_us'] = .485*df['debug[4]']
        derived['pitch_mix_from_logged_motors_us'] = actual_pitch
        derived['pitch_mix_comparison_valid'] = clean
        for i in range(3):
            derived[f'rate_error_{i}_dps'] = df[f'setpoint[{i}]']-df[f'gyroADC[{i}]']
        derived.to_csv(OUT/f'log{n}-derived.csv',index=False)
        samples=[]
        for sec in np.arange(np.ceil(df.time.iloc[0]/1e6*2)/2,df.time.iloc[-1]/1e6,.5):
            w = df[(df.time>=sec*1e6)&(df.time<(sec+.5)*1e6)]
            if len(w):
                samples.append({'time_s':sec,'n':len(w),**{k:float(w[k].mean()) for k in ['rcCommand[3]','baroAlt']+[f'motor[{i}]' for i in range(4)]+[f'setpoint[{i}]' for i in range(3)]+[f'gyroADC[{i}]' for i in range(3)]+['axisI[2]']+[f'debug[{i}]' for i in range(8)]}})
        pd.DataFrame(samples).to_csv(OUT/f'log{n}-half-second.csv',index=False)
        results['logs'].append(res)
    (OUT/'metrics.json').write_text(json.dumps(results,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    write_report(results)
    print(json.dumps([{'id':x['id'],'audit':x['audit'],'full':x['full']} for x in results['logs']],indent=2))


if __name__ == '__main__':
    main()
