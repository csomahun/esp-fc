"""Read-only repository evidence collection; writes only this report's directory."""
from pathlib import Path
import csv, datetime, hashlib, json, re, subprocess, zipfile

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs/history/2026-08-onward'
OUT.mkdir(parents=True, exist_ok=True)
def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT).decode('utf-8', 'replace')
def write(name, data):
    (OUT / name).write_text(data, encoding='utf-8')
head = git('rev-parse', 'HEAD').strip()
write('git-context.txt', 'Collected: '+datetime.datetime.now().astimezone().isoformat()+'\nHEAD: '+head+'\n\n'+git('status','--short')+'\n'+git('branch','-avv')+'\n'+git('reflog','--date=iso'))
rows=[]
for line in git('log','--all','--since=2026-08-01T00:00:00+02:00','--reverse','--format=%H%x09%aI%x09%cI%x09%an%x09%s').splitlines():
    sha,ad,cd,author,subject=line.split('\t',4)
    ancestor=subprocess.run(['git','merge-base','--is-ancestor',sha,head],cwd=ROOT).returncode==0
    rows.append(dict(commit=sha,author_date=ad,committer_date=cd,author=author,subject=subject,ancestor_of_HEAD=ancestor))
with (OUT/'commits.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
write('tracked-files.txt',git('ls-files'))
for name,a,b in [('01-gyro','120a1a6','b10b428'),('02-expanded','b10b428','fe36de3'),('03-rollback-and-rebuild','fe36de3','fdbd120')]:
    write(name+'-changes.txt',git('diff','--stat',a,b)+'\n'+git('diff','--name-status',a,b))
    write(name+'-control.patch',git('diff',a,b,'--','src/main.cpp','platformio.ini','lib/Espfc/src/Controller.cpp','lib/Espfc/src/Espfc.cpp','lib/Espfc/src/Control/Pid.cpp','lib/Espfc/src/Output/Mixer.cpp','lib/EscDriver/src/EscDriverEsp32.cpp','lib/EscDriver/src/EscDriverEsp32.h','lib/Espfc/src/Fusion.cpp','lib/Espfc/src/ModelConfig.h','lib/Espfc/src/Storage.h'))
write('04-uncommitted.patch',git('diff','--','lib/Espfc/src/Control/FlowHold.h','lib/Espfc/src/Device/FlowUart.h','test/test_flow_hold/test_flow_hold.cpp','test/test_flow_uart/test_flow_uart.cpp'))
historical=[]
for p in git('ls-tree','-r','--name-only','fe36de3','docs').splitlines():
    if p.endswith('.md') and not (ROOT/p).exists():
        historical.append('\n\n---\n\n# Archived source: fe36de3:'+p+'\n\n'+git('show','fe36de3:'+p))
write('historical-notes.md','# Historical notes, verbatim archive\n\nThese describe the historical revision, NOT the current firmware. Source commit: fe36de3d227246ff13bc77b07b37f2c020992ce8.\n'+''.join(historical))
logs=[]
for p in sorted((ROOT/'.pio').glob('*.log')):
    raw=p.read_bytes()
    s=raw.decode('utf-16' if raw.startswith((b'\xff\xfe',b'\xfe\xff')) else 'utf-8',errors='replace')
    matches=[x.strip() for x in s.splitlines() if re.search(r'\b(?:PASSED|FAILED|SUCCESS)\b|\d+ test cases|RAM:|Flash:',x)]
    logs.append(dict(path=p.relative_to(ROOT).as_posix(),mtime=datetime.datetime.fromtimestamp(p.stat().st_mtime).astimezone().isoformat(),sha256=hashlib.sha256(raw).hexdigest(),result_lines=matches[-24:]))
write('build-test-log-evidence.json',json.dumps(logs,ensure_ascii=False,indent=2))
backup=ROOT/'backups/before-pre-oct02-restore-20261006-151848'
parts=[]
for n in ['HEAD.txt','restore-provenance.txt']:
    if (backup/n).exists(): parts.append(n+'\n'+(backup/n).read_text(encoding='utf-8-sig',errors='replace'))
for n in ['working-tree.zip','recovered-oct01-tree.zip']:
    if (backup/n).exists():
        with zipfile.ZipFile(backup/n) as z:
            parts.append(n+'\n'+'\n'.join(z.namelist()))
            for p in z.namelist():
                if p.endswith(('PWM-416-AUDIT.md','DISARM-MOTOR-AUDIT.md')):
                    parts.append('\nARCHIVED CONTENT '+p+'\n'+z.read(p).decode('utf-8','replace'))
write('rollback-backup-evidence.txt','\n\n'.join(parts))
print(json.dumps({'HEAD':head,'commits':len(rows),'logs':len(logs),'historical_documents':len(historical),'output':str(OUT)},ensure_ascii=False))
