"""Keep the original detector alive. Only the bridge can request a new session."""
import json
import signal
import subprocess
import sys

import rclpy
from std_msgs.msg import String
from person_follower.follower_node import PersonFollowerNode
from person_follower.types import FollowerState
from follow import validate
from photo_tracker import PhotoTracker


class WebVision(PersonFollowerNode):
    def __init__(self):
        self.session = ''
        super().__init__()
        topic = self.get_parameter('cmd_vel_topic').value
        if self._auto_enable_chassis or self._tracker.enabled or not topic.startswith('/chassis_web/follow/'):
            raise RuntimeError('Unsafe web vision configuration')
        with self._state_lock:
            self._tracker = PhotoTracker(self._tracker, self._estimator)
        self.photo_request = None
        self.output = self.create_publisher(String, topic + '/result', 1)
        self.create_subscription(String, topic + '/session', self.configure_session, 1)

    def configure_session(self, msg):
        # Serialized with the control timer by the single-threaded executor.
        session, values, preview_id, photo = json.loads(msg.data)
        if session == self.session:
            with self._state_lock:
                self.photo_request = photo
                if photo:
                    self._tracker.request_photo(*photo)
            return

        if session:
            validate(values)
        with self._state_lock:
            tracker = self._tracker
            if preview_id and (preview_id != self.session or tracker.following or
                               set(tracker.references) != {'front', 'back'} or tracker.pending):
                return
            tracker.set_enabled(False)
            self._controller.reset()
            self._latest_track = None
            self.photo_request = None
            if not preview_id:
                tracker.clear_photos()
            if session:
                self._controller.max_linear_speed = float(values['speed'])
                self._controller.target_distance_m = float(values['distance'])
                self._controller.max_angular_speed = float(values['turn'])
                tracker.following = bool(preview_id)
                tracker.set_enabled(True)
            self.session = session

    def _publish_twist(self, linear_x, angular_z):
        if not self.session:
            return
        with self._state_lock:
            tracker = self._tracker
            if not tracker.following or tracker.state != FollowerState.LOCKED:
                linear_x = angular_z = 0.
                self._controller.reset()
            receipt = tracker.receipt if self.photo_request else None
        payload = [self.session, linear_x, angular_z, receipt]
        self.output.publish(String(data=json.dumps(payload)))


def main():
    path, prefix = sys.argv[1:3]
    camera = node = None
    try:
        if '--no-camera' not in sys.argv:
            camera = subprocess.Popen([
                'ros2', 'launch', 'orbbec_camera', 'gemini_301_series.launch.py',
                'depth_registration:=true', 'enable_color:=true', 'enable_depth:=true',
                'color_width:=848', 'color_height:=480', 'color_fps:=30',
                'depth_width:=848', 'depth_height:=480', 'depth_fps:=30'])
        rclpy.init(args=['--ros-args', '--params-file', path,
                         '-r', '__node:=chassis_web_vision',
                         '-r', '/person_follower/enable:=' + prefix + '/enable',
                         '-r', '/person_follower/relock:=' + prefix + '/relock',
                         '-r', '/chassis/enable:=' + prefix + '/unused',
                         '-r', '/cmd_vel:=' + prefix + '/unused_velocity'])
        node = WebVision()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if camera and camera.poll() is None:
            camera.send_signal(signal.SIGINT)
        if node:
            node.shutdown_safely()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if camera:
            camera.wait(timeout=3)


if __name__ == '__main__':
    main()
