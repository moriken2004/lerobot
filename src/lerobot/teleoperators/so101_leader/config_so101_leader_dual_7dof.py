from dataclasses import dataclass

from ..config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("so101_leader_dual_7dof")
@dataclass
class SO101LeaderDual7DofConfig(TeleoperatorConfig):
    port_right: str
    port_left: str
    use_degrees: bool = False
