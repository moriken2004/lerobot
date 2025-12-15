#!/usr/bin/env python
"""
グリッパーのバイラテラルテレオペレーション試験スクリプト

フォロワーのグリッパーにかかる負荷をリーダーのグリッパーにフィードバックします。
"""

import logging
import time
from dataclasses import dataclass
from pathlib import Path

import draccus

from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


@dataclass
class BilateralGripperConfig:
    """バイラテラルグリッパー制御の設定"""

    # リーダー（操作側）のポート
    leader_port: str = "/dev/tty.usbmodem59700732671"
    # フォロワー（実作業側）のポート
    follower_port: str = "/dev/tty.usbmodem5A460856121"

    # グリッパーのモーターID
    gripper_id: int = 6

    # 制御周波数 (Hz)
    fps: int = 30

    # 力覚フィードバックのゲイン（0.0〜1.0）
    # 大きいほど強いフィードバック
    force_feedback_gain: float = 1.0  # 0.5 → 1.0に増加

    # トルクリミットの最小値・最大値
    min_torque_limit: int = 30  # 50 → 30に減少（より強い抵抗）
    max_torque_limit: int = 500


class BilateralGripper:
    """グリッパーのバイラテラル制御クラス"""

    def __init__(self, config: BilateralGripperConfig):
        self.config = config

        # キャリブレーションファイルを読み込む
        logger.info("Loading calibration files...")
        leader_calib = self._load_calibration("so101_leader_dual_7dof")
        follower_calib = self._load_calibration("so101_follower_dual_7dof")

        # リーダー側のバスを初期化
        logger.info("Initializing leader bus...")
        # 左腕リーダーのグリッパーキャリブレーションを使用
        leader_gripper_calib = {
            "L_gripper": leader_calib.get("L_gripper")
        } if "L_gripper" in leader_calib else {}

        self.leader_bus = FeetechMotorsBus(
            port=config.leader_port,
            motors={
                "L_gripper": Motor(
                    config.gripper_id,
                    "sts3215",
                    MotorNormMode.RANGE_0_100
                )
            },
            calibration=leader_gripper_calib
        )

        # フォロワー側のバスを初期化
        logger.info("Initializing follower bus...")
        # 右腕フォロワーのグリッパーキャリブレーションを使用
        follower_gripper_calib = {
            "gripper_r": follower_calib.get("gripper_r")
        } if "gripper_r" in follower_calib else {}

        self.follower_bus = FeetechMotorsBus(
            port=config.follower_port,
            motors={
                "gripper_r": Motor(
                    config.gripper_id,
                    "sts3215",
                    MotorNormMode.RANGE_0_100
                )
            },
            calibration=follower_gripper_calib
        )

    def _load_calibration(self, robot_type: str) -> dict[str, MotorCalibration]:
        """キャリブレーションファイルを読み込む"""
        import json

        # LeRobotのキャリブレーションファイルパス
        # robots: ~/.cache/huggingface/lerobot/calibration/robots/{robot_type}/None.json
        # teleoperators: ~/.cache/huggingface/lerobot/calibration/teleoperators/{robot_type}/None.json
        if "leader" in robot_type:
            base_dir = Path.home() / ".cache" / "huggingface" / "lerobot" / "calibration" / "teleoperators"
        else:
            base_dir = Path.home() / ".cache" / "huggingface" / "lerobot" / "calibration" / "robots"

        calib_path = base_dir / robot_type / "None.json"

        if not calib_path.exists():
            logger.warning(f"Calibration file not found: {calib_path}")
            return {}

        logger.info(f"Loading calibration from: {calib_path}")
        with open(calib_path) as f:
            calib_data = json.load(f)

        # JSON形式からMotorCalibrationオブジェクトに変換
        calibration = {}
        for motor_name, calib_dict in calib_data.items():
            calibration[motor_name] = MotorCalibration(
                id=calib_dict["id"],
                drive_mode=calib_dict["drive_mode"],
                homing_offset=calib_dict["homing_offset"],
                range_min=calib_dict["range_min"],
                range_max=calib_dict["range_max"]
            )

        return calibration

    def connect(self):
        """モーターに接続"""
        logger.info("Connecting to motors...")
        self.leader_bus.connect()
        self.follower_bus.connect()

        # 位置制御モードに設定
        self.leader_bus.write("Operating_Mode", "L_gripper", OperatingMode.POSITION.value)
        self.follower_bus.write("Operating_Mode", "gripper_r", OperatingMode.POSITION.value)

        # リーダー：トルクを無効化（自由に動く）
        self.leader_bus.write("Torque_Enable", "L_gripper", 0)

        # フォロワー：トルクを有効化
        self.follower_bus.write("Torque_Enable", "gripper_r", 1)

        logger.info("Motors connected and configured.")

    def disconnect(self):
        """モーターから切断"""
        logger.info("Disconnecting from motors...")
        self.leader_bus.disconnect()
        self.follower_bus.disconnect()

    def run(self):
        """バイラテラル制御のメインループ"""
        logger.info("Starting bilateral control loop...")
        logger.info("Press Ctrl+C to stop")

        dt = 1.0 / self.config.fps
        prev_leader_pos = None

        try:
            while True:
                start_time = time.perf_counter()

                # 1. リーダーの位置を読み取る
                leader_pos = self.leader_bus.read("Present_Position", "L_gripper")

                # 2. フォロワーに位置指令を送る
                self.follower_bus.write("Goal_Position", "gripper_r", leader_pos)

                # 3. フォロワーの現在位置と電流を読み取る
                follower_pos = self.follower_bus.read("Present_Position", "gripper_r")
                # Present_Currentを使用（Present_Loadより正確）
                follower_load_raw = self.follower_bus.read("Present_Current", "gripper_r")

                # 4. 位置誤差を計算（フォロワーが目標位置に追従できているか）
                position_error = abs(leader_pos - follower_pos)

                # 5. 負荷検出：大きな負荷かつ位置誤差が大きい場合
                # これは「物を掴んでいて追従できない」状態を示す
                HIGH_LOAD_THRESHOLD = 15  # 負荷の閾値（調整可能）
                ERROR_THRESHOLD = 5.0  # 位置誤差の閾値（%）

                is_loaded = (follower_load_raw > HIGH_LOAD_THRESHOLD and
                            position_error > ERROR_THRESHOLD)

                # 6. 負荷検出時のみリーダーにトルクを有効化（抵抗感）
                if is_loaded:
                    # トルクを有効化して抵抗感を与える
                    self.leader_bus.write("Torque_Enable", "L_gripper", 1)
                    # 現在のリーダー位置を保持するよう指令
                    self.leader_bus.write("Goal_Position", "L_gripper", leader_pos)
                    # トルクリミットを調整
                    torque_limit = self._calculate_torque_limit(follower_load_raw)
                    self.leader_bus.write("Torque_Limit", "L_gripper", torque_limit)
                    follower_load = follower_load_raw
                else:
                    # トルクを無効化（自由に動く）
                    self.leader_bus.write("Torque_Enable", "L_gripper", 0)
                    follower_load = 0
                    torque_limit = 0

                prev_leader_pos = leader_pos

                # デバッグ情報を表示（毎回表示してデバッグ）
                status = "RESIST" if is_loaded else "FREE"
                # 負荷検出時または高負荷時は必ず表示
                if is_loaded or follower_load_raw > 30 or int(time.time() * 2) % 2 == 0:
                    load_check = "✓" if follower_load_raw > HIGH_LOAD_THRESHOLD else "✗"
                    error_check = "✓" if position_error > ERROR_THRESHOLD else "✗"
                    logger.info(
                        f"[{status}] L:{leader_pos:5.1f} F:{follower_pos:5.1f} "
                        f"Err:{position_error:4.1f}{error_check} Load:{follower_load_raw:3.0f}{load_check} "
                        f"T:{torque_limit:3d} ({is_loaded})"
                    )

                # FPS制御
                elapsed = time.perf_counter() - start_time
                sleep_time = dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            logger.info("Stopping bilateral control...")

    def _calculate_torque_limit(self, follower_load: int) -> int:
        """
        フォロワーの負荷からリーダーのトルクリミットを計算

        負荷が大きい → トルクリミットを下げる → リーダーが動かしにくくなる
        """
        # 負荷を0-200の範囲と仮定（Present_Currentの実測値に基づく）
        # Load=150で強く掴んでいる状態
        normalized_load = min(follower_load / 200.0, 1.0)

        # ゲインを適用
        feedback = normalized_load * self.config.force_feedback_gain

        # トルクリミットを計算（負荷が大きいほど小さくする）
        torque_limit = int(
            self.config.max_torque_limit -
            feedback * (self.config.max_torque_limit - self.config.min_torque_limit)
        )

        # 範囲制限
        torque_limit = max(self.config.min_torque_limit,
                          min(self.config.max_torque_limit, torque_limit))

        return torque_limit


@draccus.wrap()
def main(config: BilateralGripperConfig):
    """メイン関数"""
    logger.info("=== Bilateral Gripper Test ===")
    logger.info(f"Leader port: {config.leader_port}")
    logger.info(f"Follower port: {config.follower_port}")
    logger.info(f"Force feedback gain: {config.force_feedback_gain}")

    bilateral = BilateralGripper(config)

    try:
        bilateral.connect()
        bilateral.run()
    finally:
        bilateral.disconnect()
        logger.info("Done.")


if __name__ == "__main__":
    main()
