# go2_interface.py
# Helper class wrapping Unitree SportClient for velocity control + IMU readout.

import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.go2.sport.sport_client import SportClient


class Go2Interface:
    """Simple interface: read IMU (RPY) and send velocity (vx, vy, vyaw)."""

    def __init__(self, interface: str = "enp2s0"):
        # Set up DDS channel (network interface)
        ChannelFactoryInitialize(0, interface)

        # Subscribe to LowState for IMU data
        self._imu_state = None
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._imu_callback, 10)

        # Sport client for velocity commands
        self._cli = SportClient()
        self._cli.SetTimeout(10.0)
        self._cli.Init()

    # ---------- internal callback ----------
    def _imu_callback(self, msg: LowState_):
        self._imu_state = msg.imu_state

    # ---------- public helpers ----------
    def get_rpy(self):
        """Return (roll, pitch, yaw) in radians; (0,0,0) until first sample.
        Accepts both object-style (rpy.roll) and sequence-style (rpy[0]) layouts.
        """
        if self._imu_state is None:
            return 0.0, 0.0, 0.0

        rpy = getattr(self._imu_state, "rpy", None)
        if rpy is None:
            return 0.0, 0.0, 0.0

        # Case 1: object with attributes
        if hasattr(rpy, "roll") and hasattr(rpy, "pitch") and hasattr(rpy, "yaw"):
            return float(rpy.roll), float(rpy.pitch), float(rpy.yaw)

        # Case 2: list/tuple/array
        if isinstance(rpy, (list, tuple)) and len(rpy) >= 3:
            return float(rpy[0]), float(rpy[1]), float(rpy[2])

        # Fallback
        try:
            # Some IDL mappings expose rpy as array.array or numpy
            return float(rpy[0]), float(rpy[1]), float(rpy[2])
        except Exception:
            return 0.0, 0.0, 0.0


    def send_velocity(self, vx: float, vy: float, vyaw: float):
        """Send velocity (m/s, m/s, rad/s) via SportClient.Move()."""
        return self._cli.Move(vx, vy, vyaw)
