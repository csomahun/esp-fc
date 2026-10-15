# A fejlesztéstörténet bizonyítékmelléklete

Fő jelentés: [FEJLESZTESTORTENET-2026-08.md](../../FEJLESZTESTORTENET-2026-08.md).

Vizsgált ág: `pwm_change`; HEAD: `fdbd120fa8c3751347600aba4619db89cc2e64dd`.
A jelentés a 2026-10-11-én vizsgált munkapéldányt különválasztja a HEAD-től.

| Állomány | Tartalom |
|---|---|
| `git-context.txt` | A gyűjtés eleji státusz, ágak és reflog |
| `commits.csv` | 2026-08-01 utáni, valamely elérhető ágon szereplő commitok; `ancestor_of_HEAD` különíti el a jelenlegi ág előzményeit |
| `tracked-files.txt` | Verziókezelt állományjegyzék |
| `01-gyro-changes.txt` | `120a1a6` → `b10b428` változásjegyzék |
| `02-expanded-changes.txt` | `b10b428` → `fe36de3` változásjegyzék |
| `03-rollback-and-rebuild-changes.txt` | `fe36de3` → `fdbd120` változásjegyzék |
| `*-control.patch` | A fenti intervallumok fontos vezérlési, mixer-, platform-, tárolási és motor-driver diffjei; nem minden változott fájl teljes diffje |
| `04-uncommitted.patch` | A jelentés elején meglévő négy módosított source/test állomány diffje |
| `historical-notes.md` | A fe36de3-ban meglévő, a mai docs könyvtárból hiányzó 23 dokumentum változatlan archívuma |
| `rollback-backup-evidence.txt` | Visszaállítási eredetadat, ZIP-tartalomjegyzék, a mentésben talált PWM416 és disarm audit |
| `build-test-log-evidence.json` | 125 helyi `.pio/*.log`: fájlnév, mtime, SHA-256 és utolsó eredménysorok |

A történeti dokumentumok operatív utasításai **az akkori verzióra vonatkozó
forrásszövegek**, nem a jelenlegi drónra végrehajtandó utasítások. A régi debug69
és a mai debug69 jelentése például eltér. Ezek a dokumentumok nem írják felül
a fő jelentés verziómegkülönböztetését.

A logok időbélyege fájlrendszer-metadata, nem bizonyított implementációs vagy
feltöltési idő. Az eredménysorokból nem szabad valamennyi történeti tesztet a mai
forrásra érvényesnek tekinteni. A teljes nyers logok a helyi `.pio` könyvtárban
maradtak; az itt tárolt hash a későbbi összevetést szolgálja.

Gyűjtőscript: [collect_2026_evidence.py](../collect_2026_evidence.py).
Az újrafuttatás frissíti a mellékletet az akkor elérhető állapotra; a mostani
bizonyítékcsomagot előtte külön archiválni célszerű.

E munka során sem firmware-forrás, sem konfiguráció, sem korábbi mérési adat
nem változott. A már meglévő négyfájlos firmware/test diff az ellenőrzés végén
bájtszinten egyezett a gyűjtött patch szövegével. Új firmware-build, tesztfuttatás
vagy feltöltés nem történt; a fő jelentés a történeti teszteredményeket közli.
