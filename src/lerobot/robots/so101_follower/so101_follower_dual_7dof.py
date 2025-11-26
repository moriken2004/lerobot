import logging
import time
from functools import cached_property
from typing import Any

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus as _BaseBus
from lerobot.motors.feetech import OperatingMode
from lerobot.motors.utils import RobustFeetechMotorsBus

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from .config_so101_follower_dual_7dof import SO101FollowerDual7DofConfig

logger = logging.getLogger(__name__)


class SO101FollowerDual7Dof(Robot):
    """
    SO-101 Dual Follower Robot with 7 DOF per arm (14 motors total).

    This is an extended version of SO101FollowerDual with an additional joint per arm.
    Each arm has 7 motors:
    - shoulder_pan (ID 1)
    - shoulder_lift (ID 2)
    - elbow_flex (ID 3)
    - wrist_flex (ID 4)
    - wrist_roll (ID 5)
    - gripper (ID 6)
    - extra_joint (ID 7) - Additional STS3250 motor
    """

    config_class = SO101FollowerDual7DofConfig
    name = "so101_follower_dual_7dof"

    def __init__(self, config: SO101FollowerDual7DofConfig):
        super().__init__(config)
        self.config = config
        norm_mode = (
            MotorNormMode.DEGREES
            if config.use_degrees
            else MotorNormMode.RANGE_M100_100
        )

        _base_left = _BaseBus(
            port=config.left_port,
            motors={
                "shoulder_pan_l": Motor(1, "sts3215", norm_mode),
                "shoulder_lift_l": Motor(2, "sts3215", norm_mode),
                "elbow_flex_l": Motor(3, "sts3215", norm_mode),
                "wrist_flex_l": Motor(4, "sts3215", norm_mode),
                "wrist_roll_l": Motor(5, "sts3215", norm_mode),
                "gripper_l": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
                "extra_joint_l": Motor(7, "sts3250", norm_mode),
            },
            calibration=self.calibration,
        )
        self.left_bus = RobustFeetechMotorsBus(_base_left)

        _base_right = _BaseBus(
            port=config.right_port,
            motors={
                "shoulder_pan_r": Motor(1, "sts3215", norm_mode),
                "shoulder_lift_r": Motor(2, "sts3215", norm_mode),
                "elbow_flex_r": Motor(3, "sts3215", norm_mode),
                "wrist_flex_r": Motor(4, "sts3215", norm_mode),
                "wrist_roll_r": Motor(5, "sts3215", norm_mode),
                "gripper_r": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
                "extra_joint_r": Motor(7, "sts3250", norm_mode),
            },
            calibration=self.calibration,
        )
        self.right_bus = RobustFeetechMotorsBus(_base_right)
        self.cameras = make_cameras_from_configs(config.cameras)

    @property
    def _motors_ft(self) -> dict[str, type]:
        motors = {**self.left_bus.motors, **self.right_bus.motors}
        return {f"{name}.pos": float for name in motors}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3)
            for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._motors_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._motors_ft

    @property
    def is_connected(self) -> bool:
        bus_connected = any(
            getattr(bus, "is_connected", False) for bus in (self.left_bus, self.right_bus)
        )
        cams_connected = all(cam.is_connected for cam in self.cameras.values())
        return bus_connected and cams_connected

    def connect(self, calibrate: bool = False) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        for name, bus in (("left", self.left_bus), ("right", self.right_bus)):
            try:
                bus.connect()
            except Exception as e:
                logger.error(f"[{self.name}] {name} bus connect failed: {e}")

        if calibrate and not self.is_calibrated:
            self.calibrate()

        for cam in self.cameras.values():
            cam.connect()

        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        calibrated = []
        for bus in (self.left_bus, self.right_bus):
            try:
                if getattr(bus, "is_connected", False):
                    calibrated.append(bus.is_calibrated)
            except Exception as e:
                logger.warning(f"[{self.name}] is_calibrated check failed on {getattr(bus, 'port', '?')}: {e}")
        return any(calibrated)

    def calibrate(self) -> None:
        # Left arm calibration
        print("\n=== LEFT ARM Calibration ===")
        logger.info(f"Running calibration of {self.left_bus.port}")
        self.left_bus.disable_torque()
        for motor in self.left_bus.motors:
            self.left_bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        input(f"Move LEFT arm ({self.left_bus.port}) to middle of its range and press ENTER...")
        homing_offsets_left = self.left_bus.set_half_turn_homings()

        print("Move all LEFT arm joints sequentially through range. Press ENTER to stop...")
        range_mins_left, range_maxes_left = self.left_bus.record_ranges_of_motion()

        for motor, m in self.left_bus.motors.items():
            self.calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets_left[motor],
                range_min=range_mins_left[motor],
                range_max=range_maxes_left[motor],
            )
        bus_calib_left = {m: self.calibration[m] for m in self.left_bus.motors}
        self.left_bus.write_calibration(bus_calib_left)

        # Right arm calibration
        print("\n=== RIGHT ARM Calibration ===")
        logger.info(f"Running calibration of {self.right_bus.port}")
        self.right_bus.disable_torque()
        for motor in self.right_bus.motors:
            self.right_bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        input(f"Move RIGHT arm ({self.right_bus.port}) to middle of its range and press ENTER...")
        homing_offsets_right = self.right_bus.set_half_turn_homings()

        print("Move all RIGHT arm joints sequentially through range. Press ENTER to stop...")
        range_mins_right, range_maxes_right = self.right_bus.record_ranges_of_motion()

        for motor, m in self.right_bus.motors.items():
            self.calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets_right[motor],
                range_min=range_mins_right[motor],
                range_max=range_maxes_right[motor],
            )
        bus_calib_right = {m: self.calibration[m] for m in self.right_bus.motors}
        self.right_bus.write_calibration(bus_calib_right)

        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        for bus in [self.left_bus, self.right_bus]:
            if not getattr(bus, "is_connected", False):
                continue
            with bus.torque_disabled():
                bus.configure_motors()
                for motor in bus.motors:
                    bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)
                    bus.write("P_Coefficient", motor, 16)
                    bus.write("I_Coefficient", motor, 0)
                    bus.write("D_Coefficient", motor, 32)

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        obs = {}
        for bus in [self.left_bus, self.right_bus]:
            if not getattr(bus, "is_connected", False):
                continue
            start = time.perf_counter()
            pos = bus.sync_read("Present_Position")
            obs.update({f"{k}.pos": v for k, v in pos.items()})
            dt = (time.perf_counter() - start) * 1e3
            logger.debug(f"{self} read {bus.port}: {dt:.1f}ms")

        for cam_key, cam in self.cameras.items():
            obs[cam_key] = cam.async_read()

        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        action_sent: dict[str, float] = {}

        for bus in (self.left_bus, self.right_bus):
            if not getattr(bus, "is_connected", False):
                continue
            # Extract keys relevant to this bus
            goals = {
                k.removesuffix(".pos"): v
                for k, v in action.items()
                if k.removesuffix(".pos") in bus.motors
            }

            # Skip if no relevant keys
            if not goals:
                continue

            # Apply safety clipping if configured
            if self.config.max_relative_target is not None:
                present = bus.sync_read("Present_Position")
                goals = ensure_safe_goal_position(
                    {m: (g, present[m]) for m, g in goals.items()},
                    self.config.max_relative_target,
                )
            # Send goals
            bus.sync_write("Goal_Position", goals)
            action_sent.update({f"{m}.pos": v for m, v in goals.items()})

        return action_sent

    def disconnect(self):
        for bus in [self.left_bus, self.right_bus]:
            try:
                if getattr(bus, "is_connected", False):
                    bus.disconnect(self.config.disable_torque_on_disconnect)
            except Exception as e:
                logger.warning(f"{self} disconnect warning on {getattr(bus, 'port', '?')}: {e}")
        for cam in self.cameras.values():
            cam.disconnect()
        logger.info(f"{self} disconnected.")

    def setup_motors(self, motor: str | None = None) -> None:
        """
        Setup motor IDs for the dual 7-DOF arms.

        If motor name is provided, only that motor is set up.
        Otherwise, all motors are set up sequentially in reversed order.
        """
        # Right arm
        if motor is None or motor in self.right_bus.motors:
            motors_to_setup = [motor] if motor else reversed(self.right_bus.motors)
            for m in motors_to_setup:
                input(f"[right] Connect the controller board to '{m}' motor only and press ENTER")
                self.right_bus.setup_motor(m)
        # Left arm
        if motor is None or motor in self.left_bus.motors:
            motors_to_setup = [motor] if motor else reversed(self.left_bus.motors)
            for m in motors_to_setup:
                input(f"[left] Connect the controller board to '{m}' motor only and press ENTER")
                self.left_bus.setup_motor(m)
