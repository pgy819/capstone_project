# PlatformIO custom targets for env rcws5 (VS Code: PlatformIO > PROJECT TASKS > rcws5 > Custom).
# Close the serial monitor first: the script needs the ST-LINK VCP port.
Import("env")  # noqa: F821
import os

tool = os.path.normpath(os.path.join(env.subst("$PROJECT_DIR"), "..", "tools", "s2_autotune.py"))  # noqa: F821

env.AddCustomTarget(  # noqa: F821
    name="autotune",
    dependencies=None,
    actions=['"$PYTHONEXE" "%s"' % tool],
    title="S2 autotune",
    description="Stage 2 leveller gain sweep (base still), saves the result",
)
env.AddCustomTarget(  # noqa: F821
    name="s2check",
    dependencies=None,
    actions=['"$PYTHONEXE" "%s" --check' % tool],
    title="S2 step check",
    description="Step response of the current gains, both axes (no save)",
)
env.AddCustomTarget(  # noqa: F821
    name="s2record",
    dependencies=None,
    actions=['"$PYTHONEXE" "%s" --record 30' % tool],
    title="S2 record 30 s",
    description="Levelling on with the stored gains, 100 Hz telemetry for 30 s (shake test)",
)
