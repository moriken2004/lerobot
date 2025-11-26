#!/usr/bin/env python
import csv
import json
import logging
import subprocess
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import draccus  # type: ignore
from playsound import playsound

from lerobot.robots import RobotConfig
from lerobot.robots.utils import make_robot_from_config
from lerobot.teleoperators import TeleoperatorConfig
from lerobot.teleoperators.utils import make_teleoperator_from_config

logger = logging.getLogger(__name__)

# 再起動不可能なエラー（設定ミスなど、再起動しても無意味なもの）
FATAL_ERRORS = (
    ValueError,      # 設定値の型エラー
    AttributeError,  # クラスやモジュールが存在しない
    ImportError,     # インポートエラー
    ModuleNotFoundError,
    TypeError,       # 型エラー
)


# ──────────────────────────────────────────────────────────────
# ① Draccus が読む "１つだけ" の設定クラスを定義
# ──────────────────────────────────────────────────────────────
@dataclass
class DualTeleopConfig:
    leader: TeleoperatorConfig
    robot: RobotConfig
    fps: int = 30
    warn_temp_c: int = 55   # 温度警告 (読み上げのみ)
    stop_temp_c: int = 70   # 温度強制停止 (トルクオフして終了)
    enable_temperature_monitor: bool = True  # False にすると温度監視を完全に無効化
    min_valid_temp_c: int = -20  # 有効な温度の最小値（センサーエラー検出用）
    max_valid_temp_c: int = 100  # 有効な温度の最大値（センサーエラー検出用）
    temp_poll_sec: float = 1.0
    overheat_duration_sec: float = 3.0  # 停止閾値を超えた状態がこの秒数継続したら停止（瞬間的なスパイクを無視）
    ignored_temp_motors: list = None  # 温度監視から除外するモーター名のリスト（例: ["elbow_flex_l"]）
    max_temp_jump_c: int = 30  # 前回からの温度上昇がこれを超えたら異常値として無視（センサーグリッチ検出用）
    temp_log_dir: str = "temperature_logs"  # 温度データログの保存ディレクトリ


# ──────────────────────────────────────────────────────────────
# 温度データロギング関数
# ──────────────────────────────────────────────────────────────
def log_temperature_event(cfg: DualTeleopConfig, event_type: str, temps: dict,
                         max_temp: float, max_temp_motor: str,
                         valid_temps: dict, invalid_temps: dict):
    """
    温度警告・オーバーヒート時のセンサー生データをログに保存

    Args:
        cfg: 設定
        event_type: イベントタイプ ("warning" or "overheat")
        temps: 全モーターの生データ
        max_temp: 最高温度
        max_temp_motor: 最高温度のモーター
        valid_temps: 有効な温度データ
        invalid_temps: 無効な温度データ
    """
    try:
        # ログディレクトリを作成
        log_dir = Path(cfg.temp_log_dir)
        log_dir.mkdir(parents=True, exist_ok=True)

        # タイムスタンプ
        timestamp = datetime.now()
        timestamp_str = timestamp.strftime("%Y%m%d_%H%M%S_%f")

        # CSVファイル（時系列データ用）
        csv_file = log_dir / "temperature_events.csv"
        csv_exists = csv_file.exists()

        with open(csv_file, 'a', newline='') as f:
            writer = csv.writer(f)

            # ヘッダー（初回のみ）
            if not csv_exists:
                writer.writerow([
                    "timestamp", "event_type", "max_temp", "max_temp_motor",
                    "all_motors_json", "valid_count", "invalid_count"
                ])

            # データ行
            writer.writerow([
                timestamp.isoformat(),
                event_type,
                max_temp,
                max_temp_motor,
                json.dumps(temps, ensure_ascii=False),
                len(valid_temps),
                len(invalid_temps)
            ])

        # JSONファイル（詳細データ用）- 各イベントごとに個別ファイル
        json_file = log_dir / f"{event_type}_{timestamp_str}.json"

        event_data = {
            "timestamp": timestamp.isoformat(),
            "event_type": event_type,
            "max_temperature": max_temp,
            "max_temp_motor": max_temp_motor,
            "thresholds": {
                "warn_temp_c": cfg.warn_temp_c,
                "stop_temp_c": cfg.stop_temp_c,
                "min_valid_temp_c": cfg.min_valid_temp_c,
                "max_valid_temp_c": cfg.max_valid_temp_c,
                "max_temp_jump_c": cfg.max_temp_jump_c,
            },
            "all_motors": temps,
            "valid_temperatures": valid_temps,
            "invalid_temperatures": {
                k: {"value": v[0], "reason": v[1]}
                for k, v in invalid_temps.items()
            },
            "statistics": {
                "total_motors": len(temps),
                "valid_motors": len(valid_temps),
                "invalid_motors": len(invalid_temps),
            }
        }

        with open(json_file, 'w', encoding='utf-8') as f:
            json.dump(event_data, f, ensure_ascii=False, indent=2)

        logger.info(f"[TEMP LOG] 温度データを保存: {json_file}")

    except Exception as e:
        logger.error(f"[TEMP LOG] 温度データの保存に失敗: {e}")


# ──────────────────────────────────────────────────────────────
# テレオペレーション実行関数（1回の実行）
# ──────────────────────────────────────────────────────────────
def run_teleoperation(cfg: DualTeleopConfig):
    """
    テレオペレーションを1回実行する。
    正常終了（KeyboardInterrupt）の場合は True を返す。
    その他のエラーは例外を投げる。
    """
    leader = None
    robot = None

    def _iter_buses(r):
        buses = []
        for attr in ("left_bus", "right_bus", "left_arm_bus", "right_arm_bus", "bus"):
            b = getattr(r, attr, None)
            if b is None:
                continue
            if isinstance(b, (list, tuple)):
                buses.extend([x for x in b if hasattr(x, "motors") and hasattr(x, "read")])
            elif hasattr(b, "motors") and hasattr(b, "read"):
                buses.append(b)
        # unique by id
        uniq, seen = [], set()
        for b in buses:
            if id(b) not in seen:
                uniq.append(b)
                seen.add(id(b))
        return uniq

    def _say(msg: str):
        try:
            subprocess.run(["say", msg], check=False)
        except Exception:
            pass

    try:
        playsound("/Users/morikenichirou/Downloads/pong.mp3")

        logger.info("[Teleoperate] デバイスを初期化中...")
        leader = make_teleoperator_from_config(cfg.leader)
        robot = make_robot_from_config(cfg.robot)

        logger.info("[Teleoperate] デバイスに接続中...")
        leader.connect(calibrate=False)
        robot.connect(calibrate=False)

        dt = 1.0 / cfg.fps
        error_count = 0
        max_consecutive_errors = 10
        last_action = None
        last_temp_check = 0.0
        warned_high_temp = False
        overheat_start_time = None  # 停止閾値を超えた時刻を記録（連続時間判定用）
        previous_temps = {}  # 前回の温度記録（急激な温度変化検出用）
        buses = _iter_buses(robot)

        # 起動時に初期値を取得（最大10回リトライ）
        logger.info("[Teleoperate] 起動中: 初期値を取得しています...")
        for i in range(10):
            try:
                last_action = leader.get_action()
                if last_action:
                    logger.info(f"[Teleoperate] 初期値取得成功 ({i+1}回目)")
                    break
            except Exception as e:
                logger.warning(f"[Teleoperate] 初期値取得失敗 ({i+1}/10): {e}")
                time.sleep(0.5)

        if not last_action:
            raise ConnectionError("初期値の取得に失敗しました。リーダーの接続を確認してください。")

        logger.info("[Teleoperate] テレオペレーション開始")

        while True:
            try:
                # リーダーから現在のアクションを取得
                action = leader.get_action()

                # アクションが空でなければ送信
                if action:
                    robot.send_action(action)
                    last_action = action
                    error_count = 0  # 成功したらエラーカウントをリセット
                elif last_action:
                    # アクションが空の場合は前回の値を使用
                    logger.warning("[Teleoperate] アクションが空です。前回の値を使用します。")
                    robot.send_action(last_action)
                    error_count += 1  # エラーカウントを増やす
                else:
                    # last_actionもない場合（通常は起こらない）
                    logger.error("[Teleoperate] アクションがありません。")
                    error_count += 1

                # 温度監視（低頻度）
                now = time.time()
                if cfg.enable_temperature_monitor and now - last_temp_check >= cfg.temp_poll_sec and buses:
                    last_temp_check = now
                    try:
                        temps = {}
                        for bus in buses:
                            for name in bus.motors:
                                temps[f"{bus.port}:{name}"] = bus.read(
                                    "Present_Temperature", name, normalize=False
                                )

                        # 温度バリデーション: 異常値をフィルタリング
                        valid_temps = {}
                        invalid_temps = {}
                        ignored_motors = cfg.ignored_temp_motors or []

                        for motor_id, temp in temps.items():
                            # モーター名を抽出（例: "/dev/tty.usbmodem1:elbow_flex_l" -> "elbow_flex_l"）
                            motor_name = motor_id.split(":")[-1] if ":" in motor_id else motor_id

                            # 1. ブラックリストチェック
                            if motor_name in ignored_motors:
                                invalid_temps[motor_id] = (temp, "ブラックリスト登録モーター")
                                continue

                            if isinstance(temp, (int, float)):
                                # 2. 範囲チェック
                                if not (cfg.min_valid_temp_c <= temp <= cfg.max_valid_temp_c):
                                    invalid_temps[motor_id] = (temp, f"範囲外 ({cfg.min_valid_temp_c}〜{cfg.max_valid_temp_c}°C)")
                                    continue

                                # 3. 急激な温度変化チェック
                                if motor_id in previous_temps:
                                    temp_jump = temp - previous_temps[motor_id]
                                    if temp_jump > cfg.max_temp_jump_c:
                                        invalid_temps[motor_id] = (temp, f"急激な上昇 (+{temp_jump:.1f}°C、前回{previous_temps[motor_id]}°C)")
                                        continue

                                # すべてのチェックをパス
                                valid_temps[motor_id] = temp

                        # 異常値が検出された場合はログに記録
                        if invalid_temps:
                            for motor_id, (temp, reason) in invalid_temps.items():
                                logger.warning(
                                    f"[Teleoperate] 異常な温度値を検出: {motor_id}={temp}°C ({reason}) "
                                    f"このモーターの温度は無視されます"
                                )

                        # 有効な温度を次回のために保存
                        for motor_id, temp in valid_temps.items():
                            previous_temps[motor_id] = temp

                        # デバッグ用: 全モーターの温度を定期的にログ出力（10秒ごと）
                        if int(now) % 10 == 0 and len(valid_temps) > 0:
                            temp_summary = ", ".join([f"{k.split(':')[-1]}={v}°C" for k, v in valid_temps.items()])
                            logger.info(f"[Teleoperate] 温度状態: {temp_summary}")

                        if valid_temps:
                            max_temp = max(valid_temps.values())
                            max_temp_motor = [k for k, v in valid_temps.items() if v == max_temp][0]

                            # 停止閾値チェック（連続時間判定）
                            if max_temp >= cfg.stop_temp_c:
                                if overheat_start_time is None:
                                    # 初めて閾値を超えた
                                    overheat_start_time = now
                                    logger.warning(
                                        f"[Teleoperate] モーター{max_temp_motor}の温度{max_temp}°Cが停止閾値{cfg.stop_temp_c}°Cを超過。"
                                        f"{cfg.overheat_duration_sec}秒継続したら停止します。"
                                    )
                                else:
                                    # すでに閾値を超えている状態
                                    overheat_duration = now - overheat_start_time
                                    if overheat_duration >= cfg.overheat_duration_sec:
                                        # 設定時間以上継続 → 停止
                                        logger.error(
                                            f"[Teleoperate] モーター{max_temp_motor}の温度{max_temp}°Cが"
                                            f"{overheat_duration:.1f}秒間停止閾値{cfg.stop_temp_c}°Cを超過。トルクをオフにして停止します。"
                                        )
                                        # オーバーヒート停止時の生データをログに保存
                                        log_temperature_event(cfg, "overheat", temps, max_temp, max_temp_motor,
                                                            valid_temps, invalid_temps)
                                        _say("Overheat! Stopping follower.")
                                        for bus in buses:
                                            try:
                                                bus.disable_torque()
                                            except Exception:
                                                pass
                                        raise RuntimeError("Temperature over stop threshold")
                                    else:
                                        # まだ設定時間未満
                                        remaining = cfg.overheat_duration_sec - overheat_duration
                                        logger.warning(
                                            f"[Teleoperate] 高温継続中: {max_temp_motor}={max_temp}°C "
                                            f"(停止まで残り{remaining:.1f}秒)"
                                        )
                            else:
                                # 閾値を下回った → リセット
                                if overheat_start_time is not None:
                                    logger.info(
                                        f"[Teleoperate] 温度が停止閾値を下回りました: {max_temp}°C < {cfg.stop_temp_c}°C"
                                    )
                                    overheat_start_time = None

                            # 警告閾値チェック
                            if max_temp >= cfg.warn_temp_c and not warned_high_temp:
                                warned_high_temp = True
                                logger.warning(
                                    f"[Teleoperate] 温度警告: {max_temp_motor}が{max_temp}°C (警告閾値 {cfg.warn_temp_c}°C)"
                                )
                                _say("Warning. Servo temperature high.")
                                # 温度警告時の生データをログに保存
                                log_temperature_event(cfg, "warning", temps, max_temp, max_temp_motor,
                                                    valid_temps, invalid_temps)
                            if max_temp < cfg.warn_temp_c - 2:
                                warned_high_temp = False
                    except Exception as e:
                        logger.warning(f"[Teleoperate] 温度取得に失敗: {e}")

                # エラーカウントチェック
                if error_count >= max_consecutive_errors:
                    raise ConnectionError(f"連続{max_consecutive_errors}回のエラーが発生しました。")

                time.sleep(dt)

            except ConnectionError as e:
                error_count += 1
                logger.warning(f"[Teleoperate] 通信エラー ({error_count}/{max_consecutive_errors}): {e}")

                if error_count >= max_consecutive_errors:
                    raise ConnectionError(f"連続{max_consecutive_errors}回の通信エラーが発生しました。") from e

                # エラー時は少し待つ
                time.sleep(0.1)

            except KeyboardInterrupt:
                # キーボード割り込みは上位に伝播
                raise

            except Exception as e:
                error_count += 1
                logger.error(f"[Teleoperate] 予期しないエラー ({error_count}/{max_consecutive_errors}): {e}")

                if error_count >= max_consecutive_errors:
                    raise RuntimeError(f"連続{max_consecutive_errors}回のエラーが発生しました。") from e

                time.sleep(0.1)

    except KeyboardInterrupt:
        logger.info("[Teleoperate] キーボード割り込みを受信しました。")
        return True  # 正常終了
    finally:
        logger.info("[Teleoperate] 切断中...")
        if robot:
            try:
                robot.disconnect()
            except Exception as e:
                logger.error(f"[Teleoperate] ロボット切断エラー: {e}")
        if leader:
            try:
                leader.disconnect()
            except Exception as e:
                logger.error(f"[Teleoperate] リーダー切断エラー: {e}")


# ──────────────────────────────────────────────────────────────
# メイン関数（自動再起動ループ）
# ──────────────────────────────────────────────────────────────
@draccus.wrap()
def main(cfg: DualTeleopConfig):
    """
    テレオペレーションを自動再起動ループで実行する。
    Ctrl+Cで正常終了、致命的エラーは終了、それ以外は再起動。
    """
    restart_count = 0
    max_restart_count = 100  # 無限ループ防止
    restart_delay = 5  # 再起動までの待機時間（秒）

    logger.info("=" * 60)
    logger.info("[Teleoperate] 自動再起動モードで起動します")
    logger.info("[Teleoperate] Ctrl+C で終了できます")
    logger.info("=" * 60)

    while restart_count < max_restart_count:
        try:
            # テレオペレーション実行
            result = run_teleoperation(cfg)

            # 正常終了（Ctrl+C）の場合
            if result is True:
                logger.info("[Teleoperate] 正常終了しました。")
                break

        except FATAL_ERRORS as e:
            # 致命的エラー（設定ミスなど）は再起動しても無意味
            logger.error("=" * 60)
            logger.error(f"[Teleoperate] 致命的エラーが発生しました: {type(e).__name__}")
            logger.error(f"[Teleoperate] エラー内容: {e}")
            logger.error("[Teleoperate] 設定を確認してください。")
            logger.error("=" * 60)
            sys.exit(1)

        except KeyboardInterrupt:
            # Ctrl+C（正常終了）
            logger.info("[Teleoperate] 正常終了しました。")
            break

        except Exception as e:
            # その他のエラー（通信エラーなど）は再起動
            restart_count += 1
            logger.error("=" * 60)
            logger.error(f"[Teleoperate] エラーが発生しました: {type(e).__name__}")
            logger.error(f"[Teleoperate] エラー内容: {e}")
            logger.error(f"[Teleoperate] {restart_delay}秒後に再起動します... ({restart_count}/{max_restart_count})")
            logger.error("=" * 60)

            # 再起動前に少し待つ
            try:
                for i in range(restart_delay):
                    logger.info(f"[Teleoperate] 再起動まで {restart_delay - i} 秒...")
                    time.sleep(1)
            except KeyboardInterrupt:
                logger.info("[Teleoperate] 再起動がキャンセルされました。")
                break

            logger.info(f"[Teleoperate] 再起動中... ({restart_count}回目)")

    if restart_count >= max_restart_count:
        logger.error("[Teleoperate] 再起動回数が上限に達しました。終了します。")
        sys.exit(1)

    logger.info("[Teleoperate] プログラムを終了します。")


if __name__ == "__main__":
    main()
