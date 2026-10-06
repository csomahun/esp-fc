Import("env")

# Diagnostic identity only: deliberately do not define ESPFC_REVISION, because
# that legacy macro also controls development configuration defaults.
import hashlib
import subprocess
from pathlib import Path

project_root = Path(env.subst("$PROJECT_DIR")).resolve()
try:
    build_git = subprocess.check_output(["git", "rev-parse", "--short=12", "HEAD"], cwd=str(project_root), text=True).strip()
    if subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=no"], cwd=str(project_root), text=True).strip():
        build_git += "-dirty"
except (OSError, subprocess.CalledProcessError):
    build_git = "unavailable"
source_hash = hashlib.sha256()
source_paths = [project_root / "platformio.ini", project_root / "build_identity.py"]
for folder in ("src", "lib"):
    source_paths.extend(p for p in (project_root / folder).rglob("*") if p.is_file() and p.suffix in (".h", ".hpp", ".c", ".cpp"))
for path in sorted(source_paths, key=lambda p: str(p)):
    source_hash.update(str(path.relative_to(project_root)).replace("\\", "/").encode())
    source_hash.update(path.read_bytes())
identity_dir = Path(env.subst("$BUILD_DIR")) / "identity"
identity_dir.mkdir(parents=True, exist_ok=True)
identity_file = identity_dir / "ESPFCBuildIdentity.h"
identity_text = '#define ESPFC_BUILD_GIT "' + build_git + '"\n#define ESPFC_BUILD_SOURCE_ID "' + source_hash.hexdigest()[:16] + '"\n'
if not identity_file.exists() or identity_file.read_text() != identity_text:
    identity_file.write_text(identity_text)
env.Append(BUILD_FLAGS=["-DESPFC_BUILD_ID_AVAILABLE", '-I"' + str(identity_dir) + '"'])

