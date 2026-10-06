Import("env")

env.Append(CPPPATH=[env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV/ArduinoFake/src")])

# Compile the real sensor/fusion dependencies, not a replacement AHRS.
env.BuildSources("$BUILD_DIR/imu", "$PROJECT_DIR/lib/Espfc/src", src_filter=[
    "+<Filter.cpp>", "+<Timer.cpp>", "+<Control/Pid.cpp>", "+<Controller.cpp>", "+<Control/Rates.cpp>",
    "+<Target/Queue.cpp>", "+<Sensor/BaseSensor.cpp>", "+<Fusion.cpp>", "+<Device/BusSlave.cpp>",
])
env.BuildSources("$BUILD_DIR/ahrs", "$PROJECT_DIR/lib/AHRS/src")
env.BuildSources("$BUILD_DIR/kalman", "$PROJECT_DIR/lib/Kalman/src")
