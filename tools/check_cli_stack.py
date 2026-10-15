"""Check the actual Xtensa CLI frame, not a host compiler's unrelated ABI.

Usage: python tools/check_cli_stack.py --objdump PATH --elf PATH
This does not prove a complete RTOS stack bound; it prevents this large-local
regression in the shared dispatcher. Never upload firmware from this script.
"""
import argparse
import re
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--objdump', required=True)
p.add_argument('--elf', required=True)
p.add_argument('--max-frame', type=int, default=1536)
args = p.parse_args()
text = subprocess.check_output([args.objdump, '-d', '-C', args.elf], text=True)
match = re.search(r'<Espfc::Cli::execute\(Espfc::CliCmd&, Stream&\)>:\s*\n[^\n]*\bentry\s+a1,\s*(0x[0-9a-f]+|[0-9]+)', text)
if not match:
    raise SystemExit('FAIL: CLI frame not found; inspect target/toolchain changes')
size = int(match[1], 0)
print(f'Cli::execute frame={size} bytes; budget={args.max_frame}')
raise SystemExit(0 if size <= args.max_frame else 1)
