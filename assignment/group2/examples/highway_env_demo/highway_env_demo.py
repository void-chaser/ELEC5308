"""Minimal highway-env demonstration for the Group 2 simulator adapter."""

from group2_autonomy.adapters.highway_env import HighwayEnvAdapter
from group2_autonomy.core import ControlCommand

DEMO_STEPS = 5
DEMO_THROTTLE = 0.5


def _episode_finished(adapter: HighwayEnvAdapter) -> bool:
    """Return True when the latest highway-env step ended the episode."""
    if adapter.last_step_result is None:
        return False

    _, _, terminated, truncated, _ = adapter.last_step_result

    return bool(terminated or truncated)


def main() -> None:
    """Run a short highway-env adapter demonstration."""
    try:
        import gymnasium as gym
        import highway_env  # noqa: F401
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            'Highway-env dependencies are missing. Install them with: pip install -e ".[highway]"'
        ) from exc

    env = gym.make(
        "highway-v0",
        render_mode="rgb_array",
    )

    # Use continuous longitudinal and steering commands so the environment
    # matches the simulator-independent ControlCommand interface.
    env.unwrapped.configure(
        {
            "action": {
                "type": "ContinuousAction",
            },
        }
    )

    env.reset(seed=5308)

    adapter = HighwayEnvAdapter(env)

    try:
        frame = adapter.read_frame()
        initial_state = adapter.read_vehicle_state()

        print("Group 2 highway-env demo started")
        print("Frame shape:", frame.image.shape)
        print("Initial position:", initial_state.position)
        print("Initial speed:", initial_state.speed_mps)

        # Apply a small forward throttle for several simulation steps.
        for _ in range(DEMO_STEPS):
            state = adapter.read_vehicle_state()

            command = ControlCommand(
                steering=0.0,
                throttle=DEMO_THROTTLE,
                brake=0.0,
                timestamp=state.timestamp,
            )

            adapter.apply_control(command)

            if _episode_finished(adapter):
                print("Highway-env episode ended during acceleration")
                return

        accelerated_state = adapter.read_vehicle_state()

        print("Position after acceleration:", accelerated_state.position)
        print("Speed after acceleration:", accelerated_state.speed_mps)

        # Finish the demonstration with a full braking command.
        brake_command = ControlCommand(
            steering=0.0,
            throttle=0.0,
            brake=1.0,
            timestamp=accelerated_state.timestamp,
        )

        adapter.apply_control(brake_command)

        if _episode_finished(adapter):
            print("Highway-env episode ended after braking")
            return

        final_state = adapter.read_vehicle_state()

        print("Final position:", final_state.position)
        print("Final speed:", final_state.speed_mps)
        print("Highway-env adapter demo completed")

    finally:
        env.close()


if __name__ == "__main__":
    main()
