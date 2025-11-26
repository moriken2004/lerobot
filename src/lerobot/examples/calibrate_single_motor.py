#!/usr/bin/env python
#
# Calibrate a single motor while preserving the rest of the robot's calibration.
#
# Example (right gripper on so101 7dof dual follower):
# python -m lerobot.examples.calibrate_single_motor \
#   --robot.type=so101_follower_dual_7dof \
#   --robot.right_port=/dev/tty.usbmodem5A460856121 \
#   --robot.left_port=/dev/tty.usbmodemLEFT \
#   --robot.id=follower_so101_7dof \
#   --motor gripper_r

from dataclasses import dataclass

import draccus

from lerobot.motors import MotorCalibration
from lerobot.robots import RobotConfig, make_robot_from_config


@dataclass
class SingleMotorCalibConfig:
    robot: RobotConfig
    # Key of the motor to recalibrate (e.g. "gripper_r" on so101_follower_dual_7dof)
    motor: str


@draccus.wrap()
def calibrate_single_motor(cfg: SingleMotorCalibConfig):
    robot = make_robot_from_config(cfg.robot)
    motor = cfg.motor

    # Figure out which bus holds this motor
    if hasattr(robot, "bus") and motor in getattr(robot.bus, "motors", {}):
        buses = [(None, robot.bus)]
    else:
        buses = []
        if hasattr(robot, "left_bus") and motor in getattr(robot.left_bus, "motors", {}):
            buses.append(("left", robot.left_bus))
        if hasattr(robot, "right_bus") and motor in getattr(robot.right_bus, "motors", {}):
            buses.append(("right", robot.right_bus))

    if not buses:
        raise ValueError(f"Motor '{motor}' not found in robot definition.")

    bus_label, bus = buses[0]
    bus_port = getattr(bus, "port", "?")

    # Avoid full robot calibration; we only need the relevant bus.
    bus.connect()

    try:
        bus.disable_torque(motor)

        input(f"[{bus_label or 'bus'}:{bus_port}] Move '{motor}' to the middle of its range, then press ENTER...")
        homing_offsets = bus.set_half_turn_homings(motors=[motor])

        print(f"[{bus_label or 'bus'}:{bus_port}] Move '{motor}' through full range. Press ENTER to finish...")
        range_mins, range_maxes = bus.record_ranges_of_motion(motors=[motor])

        existing_calib = robot.calibration.copy()
        drive_mode = existing_calib[motor].drive_mode if motor in existing_calib else 0

        # Update only the selected motor entry, keep others untouched.
        existing_calib[motor] = MotorCalibration(
            id=bus.motors[motor].id,
            drive_mode=drive_mode,
            homing_offset=homing_offsets[motor],
            range_min=range_mins[motor],
            range_max=range_maxes[motor],
        )

        # Write calibration only for motors on this bus (but keep full dict in file)
        bus_calib = {m: existing_calib[m] for m in bus.motors if m in existing_calib}
        bus.write_calibration(bus_calib)
        robot.calibration = existing_calib
        robot._save_calibration()

        print(f"Updated calibration for '{motor}' saved to {robot.calibration_fpath}")
    finally:
        bus.disconnect()


if __name__ == "__main__":
    calibrate_single_motor()
