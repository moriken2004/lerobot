#!/usr/bin/env python

import logging
import time  # noqa: F401

from lerobot.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus as _BaseBus
from lerobot.motors.feetech import OperatingMode
from lerobot.motors.utils import RobustFeetechMotorsBus

from ..teleoperator import Teleoperator
from .config_so101_leader_dual import SO101LeaderDualConfig  # 別途作成が必要

logger = logging.getLogger(__name__)


class SO101LeaderDual(Teleoperator):
    """
    Dual-arm version of SO-101 Leader.
    """

    config_class = SO101LeaderDualConfig
    name = "so101_leader_dual"

    def __init__(self, config: SO101LeaderDualConfig):
        super().__init__(config)
        self.config = config
        norm_mode = (
            MotorNormMode.DEGREES
            if config.use_degrees
            else MotorNormMode.RANGE_M100_100
        )

        # 右腕
        _base_right = _BaseBus(
            port=config.port_right,
            motors={
                "R_shoulder_pan": Motor(1, "sts3215", norm_mode),
                "R_shoulder_lift": Motor(2, "sts3215", norm_mode),
                "R_elbow_flex": Motor(3, "sts3215", norm_mode),
                "R_wrist_flex": Motor(4, "sts3215", norm_mode),
                "R_wrist_roll": Motor(5, "sts3215", norm_mode),
                "R_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
            },
            calibration=self.calibration,
        )
        self.bus_right = RobustFeetechMotorsBus(_base_right)

        # 左腕
        _base_left = _BaseBus(
            port=config.port_left,
            motors={
                "L_shoulder_pan": Motor(1, "sts3215", norm_mode),
                "L_shoulder_lift": Motor(2, "sts3215", norm_mode),
                "L_elbow_flex": Motor(3, "sts3215", norm_mode),
                "L_wrist_flex": Motor(4, "sts3215", norm_mode),
                "L_wrist_roll": Motor(5, "sts3215", norm_mode),
                "L_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
            },
            calibration=self.calibration,
        )
        self.bus_left = RobustFeetechMotorsBus(_base_left)

    @property
    def action_features(self) -> dict[str, type]:
        return {
            **{f"{motor}.pos": float for motor in self.bus_right.motors},
            **{f"{motor}.pos": float for motor in self.bus_left.motors},
        }

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.bus_right.is_connected and self.bus_left.is_connected

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.bus_right.connect()
        self.bus_left.connect()

        if not self.is_calibrated and calibrate:
            self.calibrate()

        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return self.bus_right.is_calibrated and self.bus_left.is_calibrated

    def calibrate(self) -> None:
        logger.info(f"\nRunning calibration of {self}")
        self.bus_right.disable_torque()
        self.bus_left.disable_torque()

        for bus in [self.bus_right, self.bus_left]:
            for motor in bus.motors:
                bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        input(f"Move {self} arms to neutral positions and press ENTER....")
        homing_offsets_right = self.bus_right.set_half_turn_homings()
        homing_offsets_left = self.bus_left.set_half_turn_homings()

        print("Move all joints through full range. Press ENTER to stop...")
        mins_r, maxs_r = self.bus_right.record_ranges_of_motion()
        mins_l, maxs_l = self.bus_left.record_ranges_of_motion()

        calib_r: dict[str, MotorCalibration] = {}
        for motor, m in self.bus_right.motors.items():
            calib_r[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets_right[motor],
                range_min=mins_r[motor],
                range_max=maxs_r[motor],
            )
        calib_l: dict[str, MotorCalibration] = {}
        for motor, m in self.bus_left.motors.items():
            calib_l[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets_left[motor],
                range_min=mins_l[motor],
                range_max=maxs_l[motor],
            )

        self.calibration = {**calib_r, **calib_l}

        # バスごとには従来どおり専用 dict を渡す
        self.bus_right.write_calibration(calib_r)
        self.bus_left.write_calibration(calib_l)
        self._save_calibration()
        print(f"Calibration saved to {self.calibration_fpath}")

    def configure(self) -> None:
        for bus in [self.bus_right, self.bus_left]:
            bus.disable_torque()
            bus.configure_motors()
            for motor in bus.motors:
                bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

    def setup_motors(self) -> None:
        for label, bus in [("right", self.bus_right), ("left", self.bus_left)]:
            for motor in reversed(bus.motors):
                input(
                    f"[{label}] Connect the controller board to the '{motor}' motor only and press enter."
                )
                bus.setup_motor(motor)
                print(f"[{label}] '{motor}' motor id set to {bus.motors[motor].id}")

    def get_action(self) -> dict[str, float]:
        """
        Leader 2 本の腕の現在角度を
        フォロワ用キー (例: shoulder_pan_r.pos) に変換して返す
        """
        result: dict[str, float] = {}

        # 右腕 ────────────────────────────────
        pos_r = self.bus_right.sync_read("Present_Position")
        for motor, val in pos_r.items():
            # R_shoulder_pan  → shoulder_pan_r.pos
            follower_key = motor.removeprefix("R_") + "_r.pos"
            result[follower_key] = val

        # 左腕 ────────────────────────────────
        pos_l = self.bus_left.sync_read("Present_Position")
        for motor, val in pos_l.items():
            # L_shoulder_pan → shoulder_pan_l.pos
            follower_key = motor.removeprefix("L_") + "_l.pos"
            result[follower_key] = val

        return result

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        self.bus_right.disconnect()
        self.bus_left.disconnect()
        logger.info(f"{self} disconnected.")
