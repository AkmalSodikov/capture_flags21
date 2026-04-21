#!/usr/bin/env python3
"""
Project #1 — Capture the Flags
Autonomously navigates to all flags in nearest-first order using move_base,
and visualizes flags + their status in RViz via MarkerArray.

Adding flags:
  - flags.yaml (loaded at startup), AND/OR
  - clicking "Publish Point" in RViz (each click appends a new flag).
The node waits if there are no flags yet, and starts/resumes navigation
as soon as flags appear.

Visualization: add /flags_markers (MarkerArray) in RViz.
  - Red cylinder + "Flag N" label = active
  - Yellow + green radius ring    = current target
  - Captured flags are removed from display
"""
import rospy
import math
import threading
import actionlib
from geometry_msgs.msg import PoseWithCovarianceStamped, PointStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


class FlagCapture:
    def __init__(self):
        rospy.init_node('flag_capture')

        yaml_flags = rospy.get_param('~flags', [])
        self.capture_radius = rospy.get_param('~capture_radius', 0.3)
        self.frame_id = rospy.get_param('~frame_id', 'map')

        self.flags_lock = threading.Lock()
        self.flags = list(yaml_flags)             # all flags ever added
        self.captured_ids = set()
        self.pending_new_flags = False            # signal to main loop
        self.next_id = max([f['id'] for f in self.flags], default=0) + 1
        self.target_id = None

        self.current_x = None
        self.current_y = None

        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self._amcl_cb)
        rospy.Subscriber('/odom', Odometry, self._odom_cb)
        # click-to-add-flag
        rospy.Subscriber('/clicked_point', PointStamped, self._clicked_cb)

        self.marker_pub = rospy.Publisher('/flags_markers', MarkerArray,
                                          queue_size=1, latch=True)
        rospy.Timer(rospy.Duration(0.5), self._publish_markers)

        rospy.loginfo(f"Capture radius: {self.capture_radius} m")
        rospy.loginfo(f"Loaded {len(self.flags)} flag(s) from yaml. "
                      f"Click 'Publish Point' in RViz to add more.")

        rospy.loginfo("Waiting for move_base action server...")
        self.mb_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.mb_client.wait_for_server()
        rospy.loginfo("move_base connected.")

        rospy.loginfo("Waiting for initial pose from AMCL/odom...")
        rate = rospy.Rate(5)
        while not rospy.is_shutdown() and self.current_x is None:
            rate.sleep()
        rospy.loginfo(f"Got initial pose: ({self.current_x:.2f}, {self.current_y:.2f})")

    # --------- callbacks ---------
    def _amcl_cb(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def _odom_cb(self, msg):
        if self.current_x is None:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y

    def _clicked_cb(self, msg):
        with self.flags_lock:
            flag = {'id': self.next_id, 'x': msg.point.x, 'y': msg.point.y}
            self.next_id += 1
            self.flags.append(flag)
            self.pending_new_flags = True
        rospy.loginfo(f"+++ Added Flag {flag['id']} at ({flag['x']:.2f}, {flag['y']:.2f}) via click")
        self._publish_markers()

    # --------- visualization ---------
    def _publish_markers(self, _evt=None):
        arr = MarkerArray()
        with self.flags_lock:
            flags_snapshot = list(self.flags)
        for f in flags_snapshot:
            fid = f['id']
            captured = fid in self.captured_ids
            is_target = (fid == self.target_id) and not captured

            body = Marker()
            body.header.frame_id = self.frame_id
            body.header.stamp = rospy.Time.now()
            body.ns = 'flags'
            body.id = fid * 10
            body.type = Marker.CYLINDER
            body.action = Marker.DELETE if captured else Marker.ADD
            body.pose.position.x = f['x']
            body.pose.position.y = f['y']
            body.pose.position.z = 0.25
            body.pose.orientation.w = 1.0
            body.scale.x = body.scale.y = 0.15
            body.scale.z = 0.5
            if is_target:
                body.color.r, body.color.g, body.color.b, body.color.a = 1.0, 1.0, 0.0, 1.0
            else:
                body.color.r, body.color.g, body.color.b, body.color.a = 1.0, 0.0, 0.0, 1.0
            arr.markers.append(body)

            label = Marker()
            label.header.frame_id = self.frame_id
            label.header.stamp = rospy.Time.now()
            label.ns = 'flag_labels'
            label.id = fid * 10 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.DELETE if captured else Marker.ADD
            label.pose.position.x = f['x']
            label.pose.position.y = f['y']
            label.pose.position.z = 0.7
            label.pose.orientation.w = 1.0
            label.scale.z = 0.3
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f"Flag {fid}" + ("  <-- target" if is_target else "")
            arr.markers.append(label)

            if is_target:
                ring = Marker()
                ring.header.frame_id = self.frame_id
                ring.header.stamp = rospy.Time.now()
                ring.ns = 'capture_radius'
                ring.id = fid * 10 + 2
                ring.type = Marker.CYLINDER
                ring.action = Marker.ADD
                ring.pose.position.x = f['x']
                ring.pose.position.y = f['y']
                ring.pose.position.z = 0.02
                ring.pose.orientation.w = 1.0
                ring.scale.x = ring.scale.y = self.capture_radius * 2
                ring.scale.z = 0.02
                ring.color.r, ring.color.g, ring.color.b, ring.color.a = 0.0, 1.0, 0.0, 0.3
                arr.markers.append(ring)

        self.marker_pub.publish(arr)

    # --------- navigation helpers ---------
    def distance_to(self, flag):
        return math.hypot(flag['x'] - self.current_x, flag['y'] - self.current_y)

    def get_remaining(self):
        with self.flags_lock:
            self.pending_new_flags = False
            return [f for f in self.flags if f['id'] not in self.captured_ids]

    def pick_nearest(self, remaining):
        rospy.loginfo("--- Nearest-flag selection ---")
        for f in remaining:
            d = self.distance_to(f)
            rospy.loginfo(f"  Flag {f['id']} at ({f['x']:.2f}, {f['y']:.2f}): {d:.2f} m")
        nearest = min(remaining, key=self.distance_to)
        rospy.loginfo(f">>> Chose flag {nearest['id']} (nearest)")
        return nearest

    def send_goal(self, flag):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = flag['x']
        goal.target_pose.pose.position.y = flag['y']
        goal.target_pose.pose.orientation.w = 1.0
        self.mb_client.send_goal(goal)

    def wait_until_captured(self, flag):
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            dist = self.distance_to(flag)
            state = self.mb_client.get_state()
            if dist < self.capture_radius:
                self.mb_client.cancel_goal()
                rospy.loginfo(f"*** Captured flag {flag['id']}! (dist {dist:.2f} m) ***")
                return True
            if state == 3:
                rospy.loginfo(f"move_base SUCCEEDED for flag {flag['id']} (dist {dist:.2f})")
                return True
            if state == 4:
                rospy.logwarn(f"move_base ABORTED goal to flag {flag['id']} — retrying once")
                self.send_goal(flag)
            rate.sleep()
        return False

    # --------- main loop ---------
    def run(self):
        capture_order = []
        idle_logged = False

        while not rospy.is_shutdown():
            remaining = self.get_remaining()
            if not remaining:
                if not idle_logged:
                    rospy.loginfo("No flags yet. Click 'Publish Point' in RViz to add one...")
                    idle_logged = True
                rospy.sleep(0.5)
                continue
            idle_logged = False

            target = self.pick_nearest(remaining)
            self.target_id = target['id']
            self._publish_markers()
            self.send_goal(target)

            if self.wait_until_captured(target):
                self.captured_ids.add(target['id'])
                self.target_id = None
                self._publish_markers()
                capture_order.append(target['id'])
                rospy.loginfo(f"Capture order so far: {capture_order}")
            else:
                rospy.logerr(f"Failed to reach flag {target['id']}, skipping.")
                self.captured_ids.add(target['id'])     # skip it so loop moves on

        rospy.loginfo("=============================================")
        rospy.loginfo(f"Final capture order: {capture_order}")
        rospy.loginfo("=============================================")


if __name__ == '__main__':
    try:
        FlagCapture().run()
    except rospy.ROSInterruptException:
        pass
