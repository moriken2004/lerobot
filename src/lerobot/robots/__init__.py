from .config import RobotConfig
from .robot import Robot
from .utils import make_robot_from_config

# --- Dual-arm follower をレジストリへ登録 --------------------------
from .so101_follower.so101_follower_dual import SO101FollowerDual as so101_follower_dual
# so101_follower_dual を robots 名前空間に公開
from .so101_follower_dual import SO101FollowerDual as so101_follower_dual
from .so101_follower.config_so101_follower_dual import SO101FollowerDualConfig

# --- 7-DOF Dual-arm follower をレジストリへ登録 --------------------------
from .so101_follower.so101_follower_dual_7dof import SO101FollowerDual7Dof
from .so101_follower.config_so101_follower_dual_7dof import SO101FollowerDual7DofConfig
