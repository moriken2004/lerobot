# src/lerobot/motors/utils.py

import logging

from lerobot.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError  # noqa: F401

logger = logging.getLogger(__name__)


class RobustFeetechMotorsBus:
    """
    FeetechMotorsBus をラップして、読み書き時に故障モーターがあれば自動スキップする。
    """

    def __init__(self, bus):
        self._bus = bus
        # 最初は全モーターを「正常」と仮定
        self._alive = set(bus.motors.keys())
        # 最後に成功した読み取り値をキャッシュ（normalize状態別）
        self._last_read_cache = {
            "normalized": {},    # normalize=True の値
            "raw": {}            # normalize=False の値
        }

    @property
    def motors(self):
        # 故障と判定したモーターは隠す
        return {m: cfg for m, cfg in self._bus.motors.items() if m in self._alive}

    def connect(self, *args, **kwargs):
        """
        underlying の handshake で RuntimeError (モーター欠損) が出ても、
        故障モーターを _alive から除外して続行します。
        """
        # すでに接続済みなら何もしない
        if getattr(self._bus, "is_connected", False):
            logger.info("[RobustBus] 既に接続済み。connect() をスキップします。")
            return None

        try:
            # 最初の handshake あり接続
            return self._bus.connect(*args, **kwargs)
        except RuntimeError as e:
            logger.warning(f"[RobustBus] connect エラー: {e}\n"
                           "— 故障モーターを除外して handshake をスキップします。")
            # エラーメッセージから欠損IDを _alive から除去
            for line in str(e).splitlines():
                if line.strip().startswith("-"):
                    mid = int(line.strip().split()[1])
                    for name, m in self._bus.motors.items():
                        if m.id == mid:
                            self._alive.discard(name)
            # handshake=False で再接続（既に接続済み例外も無視）
            try:
                return self._bus.connect(handshake=False)
            except DeviceAlreadyConnectedError:
                logger.info("[RobustBus] underlying bus is already connected, skip.")
                return None
        except DeviceAlreadyConnectedError:
                # 念のため、二度目の connect エラーも無視
                logger.info("[RobustBus] underlying bus already connected, skip.")
                return None

    def disconnect(self, *args, **kwargs):
        return self._bus.disconnect(*args, **kwargs)

    def sync_read(self, item, **kwargs):
        """
        sync_read with retry and fallback to cached values.
        リトライ回数を増やし、エラー時は前回の値を返す。
        """
        # デフォルトでリトライ回数を3に設定（オーバーライド可能）
        num_retry = kwargs.pop("num_retry", 3)
        # normalize のデフォルトは True（motors_bus.py と同じ）
        normalize = kwargs.get("normalize", True)
        cache_key = "normalized" if normalize else "raw"

        try:
            # normalize パラメータは元のまま渡す（デフォルトはTrue）
            data = self._bus.sync_read(item, num_retry=num_retry, **kwargs)
            # 成功したら適切なキャッシュを更新
            self._last_read_cache[cache_key].update(data)
        except Exception as e:
            logger.warning(f"[RobustBus] sync_read エラー: {e}")
            logger.warning(f"[RobustBus] 前回の値をフォールバックとして使用します (normalize={normalize})")
            # 単一モーター指定なら除外
            if "motor" in kwargs:
                self._alive.discard(kwargs["motor"])
            # 適切なキャッシュから取得
            data = self._last_read_cache[cache_key].copy()

        # 返すときは alive リストでフィルタ
        result = {m: v for m, v in data.items() if m in self._alive}

        # キャッシュに値がない場合は警告
        if not result and self._alive:
            logger.error(f"[RobustBus] データ取得失敗、かつキャッシュなし。alive={self._alive}")

        return result

    def read(self, item, motor, **kwargs):
        """
        単一 read をラップ。失敗したモーターは故障扱いにしてスキップし、キャッシュがあれば返す。
        """
        normalize = kwargs.get("normalize", True)
        cache_key = "normalized" if normalize else "raw"
        if motor not in self._alive:
            return self._last_read_cache[cache_key].get(motor)
        try:
            val = self._bus.read(item, motor, **kwargs)
            self._last_read_cache[cache_key][motor] = val
            return val
        except Exception as e:
            logger.warning(f"[RobustBus] read({item}, {motor}) エラー: {e}. 故障扱いします。")
            self._alive.discard(motor)
            return self._last_read_cache[cache_key].get(motor)

    def sync_write(self, item, values, **kwargs):
        # まず alive モーターだけフィルタ
        safe = {m: v for m, v in values.items() if m in self._alive}
        if not safe:
            return {}
        try:
            return self._bus.sync_write(item, safe, **kwargs)
        except Exception as e:
            logger.warning(f"[RobustBus] sync_write エラー: {e}")
            # エラーが出ても全モーターを除外せず、次回リトライする
            # 繰り返しエラーが出るモーターは別の方法で検出される
            logger.warning(f"[RobustBus] sync_write 失敗。次回リトライします。")
            return {}


    def disable_torque(self, motors=None, num_retry=1):
        """disable_torque も例外をキャッチして故障モーターを除外"""
        try:
            return self._bus.disable_torque(motors=motors, num_retry=num_retry)
        except Exception as e:
            logger.warning(f"[RobustBus] disable_torque エラー: {e} ⇒ 故障モーターを除外します")
            bad = motors or list(self._alive)
            for name in bad:
                self._alive.discard(name)
            return None

    def write(self, addr, motor, value, **kwargs):
        """
        configure_motors() などで呼ばれる単一モーター向け write を
        故障モーターを skip するようにオーバーライド。
        """
        if motor not in self._alive:
            # このモーターは既に故障マークされているので何もしない
            return
        try:
            return self._bus.write(addr, motor, value, **kwargs)
        except Exception as e:
            logger.warning(f"[RobustBus] write({addr}, {motor}) エラー: {e}. 故障扱いします。")
            self._alive.discard(motor)
            return


    def torque_disabled(self):
        """
        元の torque_disabled() コンテキストを包んで、
        disable_torque/enable_torque の例外を吸収
        """
        base_cm = self._bus.torque_disabled()
        class CM:
            def __enter__(inner):  # noqa: N805
                try:
                    return base_cm.__enter__()
                except Exception as e:
                    logger.warning(f"[RobustBus] torque_disabled.enter エラー: {e}")
                    return None
            def __exit__(inner, exc_type, exc, tb):  # noqa: N805
                try:
                    return base_cm.__exit__(exc_type, exc, tb)
                except Exception as e:
                    logger.warning(f"[RobustBus] torque_disabled.exit エラー: {e}")
                    return False
        return CM()

# --- 既存の RobustFeetechMotorsBus の定義の後ろに追加 ---

    def configure_motors(self):
        """
        FeetechMotorsBus.configure_motors() をラップ。
        個々のモーター設定(write)でエラーが出たらそのモーターを故障扱いにしてスキップします。
        """
        # FeetechBus 側の返戻値や内部動作には依存せず、自前で一台ずつ書き込む
        # ここでは典型的な return_delay と P/I/D を設定する例を示します
        # 実際の値は FeetechMotorsBus.configure_motors と合わせること
        return_delay = 0
        for motor_name in list(self._alive):
            try:
                self.write("Return_Delay_Time", motor_name, return_delay)
                self.write("P_Coefficient", motor_name, 32)
                self.write("I_Coefficient", motor_name, 0)
                self.write("D_Coefficient", motor_name, 64)
            except Exception as e:
                logger.warning(f"[RobustBus] configure_motors で '{motor_name}' に失敗: {e} → 除外します")
                self._alive.discard(motor_name)

    def __getattr__(self, name):
        # その他メソッドは素通し
        return getattr(self._bus, name)
