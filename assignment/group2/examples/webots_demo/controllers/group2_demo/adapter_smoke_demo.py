"""Smoke test for the Group 2 Webots simulator adapter."""

from vehicle import Driver

from group2_autonomy.adapters.webots import WebotsAdapter
from group2_autonomy.core import ControlCommand

DEMO_DRIVE_DURATION_S = 2.0
DEMO_THROTTLE = 0.2


def main() -> None:
    """Verify Webots sensor input and actuator output through the adapter."""
    driver = Driver()
    adapter = WebotsAdapter(driver)

    printed_diagnostics = False
    printed_braking = False

    while driver.step() != -1:
        frame = adapter.read_frame()
        state = adapter.read_vehicle_state()

        if not printed_diagnostics:
            print("Group 2 Webots demo started")
            print("Frame shape:", frame.image.shape)
            print("Vehicle position:", state.position)
            print("Vehicle heading:", state.heading_rad)
            printed_diagnostics = True

        if state.timestamp < DEMO_DRIVE_DURATION_S:
            command = ControlCommand(
                steering=0.0,
                throttle=DEMO_THROTTLE,
                brake=0.0,
                timestamp=state.timestamp,
            )
        else:
            if not printed_braking:
                print("Applying full brake after 2 seconds")
                printed_braking = True

            command = ControlCommand(
                steering=0.0,
                throttle=0.0,
                brake=1.0,
                timestamp=state.timestamp,
            )

        adapter.apply_control(command)


if __name__ == "__main__":
    main()
