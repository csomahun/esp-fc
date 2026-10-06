Import("env")
from pathlib import Path
import re

if env.get("PIOTEST_RUNNING_NAME") == "test_motor_mapping":
    # Use the actual S3 output defines with the host HAL. Do not duplicate defaults
    # in a fixture or pretend to emulate the full ESP32 peripheral/EEPROM layout.
    root = Path(env.subst("$PROJECT_DIR"))
    source = (root / "lib/Espfc/src/Target/TargetESP32s3.h").read_text()
    defines = re.findall(r"^#define ESPFC_OUTPUT_[0-3] [^\r\n]+", source, re.M)
    assert len(defines) == 4
    header = Path(env.subst("$BUILD_DIR")) / "s3_motor_defaults.h"
    header.parent.mkdir(parents=True, exist_ok=True)
    header.write_text('#pragma once\n#include "Target/Target.h"\n' +
                      "\n".join("#undef ESPFC_OUTPUT_" + str(i) for i in range(4)) +
                      "\n" + "\n".join(defines) + "\n")
    env.Append(CXXFLAGS=["-include", str(header)])
