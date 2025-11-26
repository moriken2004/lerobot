#!/usr/bin/env python
import time

import draccus  # type: ignore

from lerobot.robots.so101_follower.config_so101_follower_dual import SO101FollowerDualConfig
from lerobot.robots.utils import make_robot_from_config
from lerobot.teleoperators.so101_leader.config_so101_leader_dual import SO101LeaderDualConfig
from lerobot.teleoperators.utils import make_teleoperator_from_config


@draccus.wrap()
def main(
    leader_port_left : str,
    leader_port_right: str,
    leader_id        : str,
    robot_left_port  : str,
    robot_right_port : str,
    robot_id         : str,
    fps              : int = 30,
):
    leader = make_teleoperator_from_config(
        SO101LeaderDualConfig(port_left=leader_port_left,
                              port_right=leader_port_right,
                              id=leader_id)
    )
    robot  = make_robot_from_config(
        SO101FollowerDualConfig(left_port =robot_left_port,
                                right_port=robot_right_port,
                                id=robot_id)
    )

    leader.connect(calibrate=False)
    robot.connect(calibrate=False)

    try:
        dt = 1.0 / fps
        while True:
            robot.send_action( leader.get_action() )
            time.sleep(dt)
    except KeyboardInterrupt:
        pass
    finally:
        robot.disconnect()
        leader.disconnect()

if __name__ == "__main__":
    main()