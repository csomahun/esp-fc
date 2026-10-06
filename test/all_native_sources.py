Import("env")
import sys
if sys.platform == "win32":
    # Match ESP32 GCC packed bitfields rather than MinGW Microsoft layout.
    env.Append(CCFLAGS=["-mno-ms-bitfields"])
env.Append(CPPPATH=[env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV/Unity/src")])
# The original native LDF builds the entire Arduino firmware, which fails with
# ArduinoFake/Windows size_t Print overloads. Build only the actual test deps.
env.BuildSources("$BUILD_DIR/legacy", "$PROJECT_DIR/lib/Espfc/src", src_filter=[
    "+<Actuator.cpp>", "+<Msp/MspParser.cpp>", "+<Device/InputCRSF.cpp>",
    "+<Rc/Crsf.cpp>", "+<Math/Crc.cpp>", "+<Device/InputIBUS.cpp>",
])
env.BuildSources("$BUILD_DIR/esc", "$PROJECT_DIR/lib/EscDriver/src")
env.BuildSources("$BUILD_DIR/printf", "$PROJECT_DIR/lib/printf/src")
if env.get("PIOTEST_RUNNING_NAME") in ("test_fc", "test_i2c_health"):
    # Reuse the existing real-mixer host adapter (only startup logging differs).
    env.BuildSources("$BUILD_DIR/fc_mixer", "$PROJECT_DIR/test/test_flow_hold", src_filter=["+<mixer_host.cpp>"])

if env.get("PIOTEST_RUNNING_NAME") in ("test_fc", "test_esc", "test_input_crsf", "test_math", "test_msp"):
    env.BuildSources("$BUILD_DIR/legacy_hooks", "$PROJECT_DIR/test/host", src_filter=["+<legacy_hooks.cpp>"])

if env.get("PIOTEST_RUNNING_NAME") == "test_i2c_health":
    env.BuildSources("$BUILD_DIR/i2c_sensor", "$PROJECT_DIR/lib/Espfc/src", src_filter=["+<Sensor/GyroSensor.cpp>", "+<Utils/FilterHelper.cpp>"])
