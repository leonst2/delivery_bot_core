"""viz node (delivery_bot_core#6): turns stack topics that RViz can't draw by itself into /viz/* MarkerArrays.

Every input is optional: the node subscribes to all of them and draws whatever arrives. Started by
stack.launch.py only with viz:=true, so the robot doesn't spend bandwidth on markers by default.
"""

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from delivery_bot_bringup.heartbeat import HeartbeatPublisher
from delivery_bot_interfaces.msg import AckermannCommand, CollisionEvent, GridStepState, Heartbeat, TrackedObstacleArray

from . import markers

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
IMU_PERIOD = 0.1  # s, the IMU arrives every physics step; 10 Hz is plenty to look at


class Viz(Node):

    def __init__(self):
        super().__init__('viz')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.wheelbase = float(self.declare_parameter('wheelbase', markers.WHEELBASE_DEFAULT).value)
        fp = {key: float(self.declare_parameter(f'footprint.{key}', value).value)
              for key, value in markers.FOOTPRINT_DEFAULTS.items()}
        self.seen = {}

        def publisher(topic, qos=10):
            return self.create_publisher(MarkerArray, topic, qos)

        self.tracks_pub = publisher('/viz/tracked_obstacles')
        self.truth_pub = publisher('/viz/ground_truth/dynamic_objects')
        self.state_pub = publisher('/viz/grid_step', LATCHED)
        self.footprint_pub = publisher('/viz/footprint', LATCHED)
        self.drive_pub = publisher('/viz/drive_cmd')
        self.imu_pub = publisher('/viz/imu')
        self.collision_pub = publisher('/viz/collisions')
        self.pose_pub = publisher('/viz/pose_covariance')

        self.create_subscription(TrackedObstacleArray, '/tracked_obstacles', self.on_tracks, 10)
        self.create_subscription(TrackedObstacleArray, '/ground_truth/dynamic_objects', self.on_truth, 10)
        self.create_subscription(GridStepState, '/grid_step/state', self.on_state, LATCHED)
        self.create_subscription(AckermannCommand, '/drive_cmd', self.on_drive, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(CollisionEvent, '/sim/collisions', self.on_collision, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_pose, 10)

        self.footprint_pub.publish(markers.footprint(Header(frame_id=self.base_frame), **fp))
        self.last_imu = None
        self.heartbeat = HeartbeatPublisher(self)
        self.heartbeat.set_status(Heartbeat.OK, 'waiting for inputs')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)

    def _seen(self, topic):
        if topic not in self.seen:
            self.seen[topic] = True
            self.heartbeat.set_status(Heartbeat.OK, 'drawing ' + ', '.join(sorted(self.seen)))

    def on_tracks(self, msg):
        self._seen('/tracked_obstacles')
        self.tracks_pub.publish(markers.tracked_obstacles(msg))

    def on_truth(self, msg):
        self._seen('/ground_truth/dynamic_objects')
        self.truth_pub.publish(markers.tracked_obstacles(msg, ns='ground_truth', rgba=(0.8, 0.8, 0.8),
                                                         outline_only=True))

    def on_state(self, msg):
        self._seen('/grid_step/state')
        self.state_pub.publish(markers.grid_step(msg, self.base_frame))

    def on_drive(self, msg):
        self._seen('/drive_cmd')
        self.drive_pub.publish(markers.drive_command(msg, self.wheelbase, self.base_frame))

    def on_imu(self, msg):
        now = self.steady.now()
        if self.last_imu is not None and (now - self.last_imu).nanoseconds < IMU_PERIOD * 1e9:
            return
        self.last_imu = now
        self._seen('/imu')
        self.imu_pub.publish(markers.imu(msg, self.base_frame))

    def on_pose(self, msg):
        self._seen('/pose')
        self.pose_pub.publish(markers.pose_covariance(msg))

    def on_collision(self, msg):
        self._seen('/sim/collisions')
        self.collision_pub.publish(markers.collision(msg, self.base_frame))


def main():
    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
