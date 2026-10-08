Import("env")
from pathlib import Path

if env.get("PIOTEST_RUNNING_NAME") == "test_rc_deadband":
    # Compile the actual production receiver processing body with a small host
    # adapter, avoiding unrelated hardware receiver constructors.
    source = (Path(env.subst("$PROJECT_DIR")) / "lib/Espfc/src/Input.cpp").read_text()
    def method(signature):
        start = source.index(signature)
        brace = source.index("{", start)
        depth = 1
        end = brace + 1
        while depth:
            depth += (source[end] == "{") - (source[end] == "}")
            end += 1
        return source[start:end].replace("Input::", "ReceiverHarness::")
    generated = Path(env.subst("$BUILD_DIR")) / "rc_deadband_generated"
    generated.mkdir(parents=True, exist_ok=True)
    (generated / "receiver_methods.h").write_text(
        method("int16_t FAST_CODE_ATTR Input::getFailsafeValue") + "\n" +
        method("void FAST_CODE_ATTR Input::processInputs"))
    env.Append(CPPPATH=[str(generated)])

    cli = (Path(env.subst("$PROJECT_DIR")) / "lib/Espfc/src/Cli.h").read_text()
    params = cli[cli.index("    enum ParamType"):cli.index("    Cli(Model& model)")]
    binding = next(line.strip().rstrip(",") for line in cli.splitlines() if 'Param(PSTR("mixer_attitude_priority")' in line)
    (generated / "cli_param.h").write_text("namespace Espfc { struct CliParamHarness {\n" + params.replace("Stream&", "CliTestStream&") +
        "static Param priority(ModelConfig& c) { return " + binding + "; }\n}; }\n")
