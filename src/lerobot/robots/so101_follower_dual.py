"""
Wrapper so `import lerobot.robots.so101_follower_dual`
returns the real SO101FollowerDual class.
"""

from .so101_follower.so101_follower_dual import SO101FollowerDual as _SO101FollowerDual

SO101FollowerDual = _SO101FollowerDual          # クラス名でも参照可
so101_follower_dual = _SO101FollowerDual        # config.type 用エイリアス