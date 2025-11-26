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
from .config_so101_follower_dual import SO101FollowerDualConfig

logger = logging.getLogger(__name__)

#@Robot.register_subclass("so101_follower_dual")
class SO101FollowerDual(Robot):
    config_class = SO101FollowerDualConfig
    name = "so101_follower_dual"

    def __init__(self, config: SO101FollowerDualConfig):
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
        return (
            self.left_bus.is_connected
            and self.right_bus.is_connected
            and all(cam.is_connected for cam in self.cameras.values())
        )

    def connect(self, calibrate: bool = False) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.left_bus.connect()
        self.right_bus.connect()
        if not self.is_calibrated and calibrate:
            self.calibrate()

        for cam in self.cameras.values():
            cam.connect()

        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return self.left_bus.is_calibrated and self.right_bus.is_calibrated

    def calibrate(self) -> None:
        for bus in [self.left_bus, self.right_bus]:
            logger.info(f"\nRunning calibration of {bus.port}")
            bus.disable_torque()
            for motor in bus.motors:
                bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

            input(f"Move {bus.port} arm to middle of its range and press ENTER...")
            homing_offsets = bus.set_half_turn_homings()

            print("Move all joints sequentially through range. Press ENTER to stop...")
            range_mins, range_maxes = bus.record_ranges_of_motion()

            for motor, m in bus.motors.items():
                self.calibration[motor] = MotorCalibration(
                    id=m.id,
                    drive_mode=0,
                    homing_offset=homing_offsets[motor],
                    range_min=range_mins[motor],
                    range_max=range_maxes[motor],
                )
            bus_calib = {m: self.calibration[m] for m in bus.motors}
            bus.write_calibration(bus_calib)

        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        for bus in [self.left_bus, self.right_bus]:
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
            # ─────────────────────────────────────────
            # ① この bus に関係するキーだけ抜き出す
            goals = {
                k.removesuffix(".pos"): v
                for k, v in action.items()
                if k.removesuffix(".pos") in bus.motors
            }

            # ② 関係するキーが 0 件ならスキップ  ← ★ 重要
            if not goals:
                continue

            # ③ 必要なら安全クリップ
            if self.config.max_relative_target is not None:
                present = bus.sync_read("Present_Position")
                goals = ensure_safe_goal_position(
                    {m: (g, present[m]) for m, g in goals.items()},
                    self.config.max_relative_target,
                )
            # ④ 送信
            try:
                bus.sync_write("Goal_Position", goals)
                action_sent.update({f"{m}.pos": v for m, v in goals.items()})
            except Exception as e:
                # 一部サーボが落ちていても他のサーボは動かすため、エラーを潰して進む
                logger.warning(f"{self} sync_write failed on {bus.port}: {e}")
                continue

        return action_sent
    
    def disconnect(self):
        for bus in [self.left_bus, self.right_bus]:
            bus.disconnect(self.config.disable_torque_on_disconnect)
        for cam in self.cameras.values():
            cam.disconnect()
        logger.info(f"{self} disconnected.")
        
    def setup_motors(self, motor: str | None = None) -> None:
        """
        --only_motor で渡された motor 名 (e.g. 'gripper_r') があれば、
        そこだけ FeetechMotorsBus.setup_motor を呼ぶ。
        None のときは両腕すべてを順番に設定します。
        """
        # 右腕
        if motor is None or motor in self.right_bus.motors:
            for m in ([motor] if motor else self.right_bus.motors):
                input(f"[right] 接続ボードを '{m}' のみにつないで ENTER を押してください")
                self.right_bus.setup_motor(m)
        # 左腕
        if motor is None or motor in self.left_bus.motors:
            for m in ([motor] if motor else self.left_bus.motors):
                input(f"[left] 接続ボードを '{m}' のみにつないで ENTER を押してください")
                self.left_bus.setup_motor(m)
