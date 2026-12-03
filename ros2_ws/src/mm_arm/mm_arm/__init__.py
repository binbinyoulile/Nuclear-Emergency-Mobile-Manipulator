"""mm_arm：UR10 机械臂与 OnRobot RG2 夹爪的 ROS 2 驱动（真机后端）。

分层与 ``mm_base`` 对齐：

- :mod:`mm_arm.protocol` —— URScript 生成 + 30003 状态包解析，纯 Python；
- :mod:`mm_arm.backend` —— 真 socket / 回环两个传输后端；
- :mod:`mm_arm.base_node` —— ROS 2 节点（话题与服务）；
- :mod:`mm_arm.selftest` —— 不需要控制柜的自检。

协议出处见 :mod:`mm_arm.protocol` 的模块注释。
"""

__all__ = ["protocol", "backend"]
