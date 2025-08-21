import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from threading import Lock

# class ViconPoseReceiver(Node):
#     def __init__(self,
#                  milou_topic="/vicon/milou/milou/pose",
#                  finot_topic="/vicon/finot/finot/pose"):
#         super().__init__('vicon_pose_receiver')

#         self.milou_pose = None
#         self.finot_pose = None
#         self.lock = Lock()

#         # Subscribe to Milou pose
#         self.create_subscription(
#             PoseStamped,
#             milou_topic,
#             self.milou_callback,
#             10
#         )
#         self.get_logger().info(f"Subscribed to: {milou_topic}")

#         # Subscribe to Finot pose
#         self.create_subscription(
#             PoseStamped,
#             finot_topic,
#             self.finot_callback,
#             10
#         )
#         self.get_logger().info(f"Subscribed to: {finot_topic}")

#     def milou_callback(self, msg):
#         with self.lock:
#             self.milou_pose = msg.pose

#     def finot_callback(self, msg):
#         with self.lock:
#             self.finot_pose = msg.pose

#     def get_latest_milou_pose(self):
#         with self.lock:
#             return self.milou_pose

#     def get_latest_finot_pose(self):
#         with self.lock:
#             return self.finot_pose

class ViconPoseReceiver(Node):
    def __init__(self, topic_milou: str = "/vicon/milou/milou/pose"):
        super().__init__("vicon_pose_receiver")
        self._lock = Lock()
        self._milou_pose = None

        # Subscribe to milou pose only
        self._sub_milou = self.create_subscription(
            PoseStamped, topic_milou, self._milou_callback, 10
        )
        self.get_logger().info(f"Subscribed to: {topic_milou}")

    def _milou_callback(self, msg: PoseStamped):
        # Thread-safe store of the latest pose
        with self._lock:
            self._milou_pose = msg.pose

    def get_latest_milou_pose(self):
        with self._lock:
            return self._milou_pose
