"""Scene-arrangement Supervisor for Issue #49 item-5 runs.

It performs one scripted stimulus: at a declared simulated time it moves a named
node out of the ego path. It never reads the ego state and never publishes any
truth about the scene to the controller, so the vehicle's obstacle decision still
comes only from its camera and LiDAR.

controllerArgs are "key=value" strings:

    release_def=INTEGRATION_OBSTACLE
    release_at_s=50.0
    release_translation=-40 -270 0.4
"""
import sys

from controller import Supervisor


def parse_arguments(argv):
    values = {}
    for item in argv:
        if "=" not in item:
            continue
        key, value = item.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def main():
    arguments = parse_arguments(sys.argv[1:])
    release_def = arguments.get("release_def")
    release_at_s = float(arguments.get("release_at_s", "inf"))
    translation_text = arguments.get("release_translation", "")
    translation = [float(value) for value in translation_text.split()]
    if len(translation) != 3:
        raise SystemExit("release_translation needs three numbers")
    robot = Supervisor()
    timestep_ms = int(robot.getBasicTimeStep())
    node = robot.getFromDef(release_def) if release_def else None
    if release_def and node is None:
        raise SystemExit(f"release_def not found: {release_def}")
    print(f"[stimulus] armed def={release_def} at={release_at_s} target={translation}", flush=True)
    released = False
    while robot.step(timestep_ms) != -1:
        now = robot.getTime()
        if not released and node is not None and now >= release_at_s:
            node.getField("translation").setSFVec3f(translation)
            released = True
            print(f"[stimulus] released def={release_def} at_s={now:.3f}", flush=True)


if __name__ == "__main__":
    main()
