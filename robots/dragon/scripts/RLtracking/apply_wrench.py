#!/usr/bin/env python3
"""Apply a constant force / torque to a Gazebo link, expressed in world or link-local frame.

Edit the CONFIG block below and just run:
  rosrun dragon apply_wrench.py
Any CONFIG value can still be overridden on the command line, e.g.
  rosrun dragon apply_wrench.py --link dragon::link2 --force 0 0 5 --frame local --point 0.2 0 0

Notes:
  * POINT is the application point in the LINK frame (offset from the link origin),
    same as the "Application Point" in Gazebo's Apply Force/Torque GUI. None -> link CoM.
  * Gazebo applies wrenches at the CoM, so the force at POINT is converted to
    force + extra torque (r x F) at the CoM. Because r (and, in local mode, F/T) rotate
    with the link, the wrench is recomputed and re-applied at RATE Hz.
  * /gazebo/clear_body_wrenches clears ALL wrenches on that link (also ones applied by
    other nodes / the GUI). It is called on every update and on exit.
"""

# ============================== CONFIG ==============================
LINK = 'dragon::link4'          # gazebo link name: <model>::<link>
FORCE = [3.0, 0.0, 0.0]     # [N]
TORQUE = [0.0, 0.0, 0.0]        # [Nm]
FRAME = 'world'                 # 'world' or 'local': frame of FORCE and TORQUE
POINT = [0.4, 0.0, 0.0]         # application point in link frame [m]; None -> CoM
RATE = 200.0                    # update rate [Hz]
DURATION = -1.0                 # sim-time seconds; < 0 -> until Ctrl-C
# --- RViz visualization (add a MarkerArray display on MARKER_TOPIC) ---
MARKER_TOPIC = '/apply_wrench/markers'
MARKER_FRAME = None             # TF frame of the link; None -> '<model>/<link>' (tf_prefix style)
FORCE_SCALE = 0.05              # arrow length per Newton [m/N]
TORQUE_SCALE = 0.2              # arrow length per Nm [m/Nm]
MARKER_RATE = 30.0              # [Hz]
# ====================================================================

import argparse

import numpy as np
import rospy
import tf.transformations as tft
from gazebo_msgs.srv import ApplyBodyWrench, BodyRequest, GetLinkProperties, GetLinkState
from geometry_msgs.msg import Point, Vector3, Wrench
from roscpp.srv import SetLoggerLevel
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def make_wrench(force, torque):
    w = Wrench()
    w.force = Vector3(*force)
    w.torque = Vector3(*torque)
    return w


class WrenchApplier:
    def __init__(self, link, force, torque, frame, point, rate, duration, marker_frame=None):
        self.link = link
        self.force = np.asarray(force, dtype=float)
        self.torque = np.asarray(torque, dtype=float)
        self.frame = frame
        self.rate = rate
        self.duration = duration

        srvs = ('/gazebo/apply_body_wrench', '/gazebo/clear_body_wrenches',
                '/gazebo/get_link_state', '/gazebo/get_link_properties')
        for srv in srvs:
            rospy.loginfo('waiting for %s', srv)
            rospy.wait_for_service(srv)
        self.apply_srv = rospy.ServiceProxy(srvs[0], ApplyBodyWrench, persistent=True)
        self.clear_srv = rospy.ServiceProxy(srvs[1], BodyRequest, persistent=True)
        self.state_srv = rospy.ServiceProxy(srvs[2], GetLinkState, persistent=True)
        props_srv = rospy.ServiceProxy(srvs[3], GetLinkProperties)

        self.silence_gazebo_info()

        # Fail early on a wrong link name.
        res = self.state_srv(link_name=self.link, reference_frame='world')
        if not res.success:
            raise RuntimeError('link "%s" not found: %s' % (self.link, res.status_message))

        # CoM and moment arm from CoM to application point, in link frame.
        props = props_srv(link_name=self.link)
        if not props.success:
            raise RuntimeError('get_link_properties failed: %s' % props.status_message)
        c = props.com.position
        self.com = np.array([c.x, c.y, c.z])
        self.point = self.com.copy() if point is None else np.asarray(point, dtype=float)
        self.arm = self.point - self.com
        rospy.loginfo('link CoM (link frame): %s, arm: %s',
                      np.round(self.com, 4).tolist(), np.round(self.arm, 4).tolist())

        # visualization
        self.marker_frame = marker_frame or self.link.replace('::', '/')
        self.marker_pub = rospy.Publisher(MARKER_TOPIC, MarkerArray, queue_size=1)
        self.marker_period = rospy.Duration(1.0 / MARKER_RATE)
        self.last_marker = rospy.Time(0)

    @staticmethod
    def silence_gazebo_info():
        """apply_body_wrench prints an INFO line on every call; raise that logger to WARN."""
        try:
            rospy.wait_for_service('/gazebo/set_logger_level', timeout=2.0)
            rospy.ServiceProxy('/gazebo/set_logger_level', SetLoggerLevel)(
                logger='ros.gazebo_ros.api_plugin', level='warn')
        except (rospy.ROSException, rospy.ServiceException) as e:
            rospy.logwarn('could not silence gazebo api_plugin INFO log: %s', e)

    def clear(self):
        try:
            self.clear_srv(body_name=self.link)
        except rospy.ServiceException as e:
            rospy.logwarn('clear_body_wrenches failed: %s', e)

    def shutdown(self):
        self.clear()
        self.clear_markers()

    # ----------------------------- markers -----------------------------
    def _marker(self, mid, mtype, rgba):
        m = Marker()
        m.header.frame_id = self.marker_frame
        m.header.stamp = rospy.Time(0)  # latest available TF
        m.ns = 'apply_wrench'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color = ColorRGBA(*rgba)
        return m

    def _arrow_with_text(self, mid, start, vec, scale, rgba, label):
        end = start + vec * scale
        arrow = self._marker(mid, Marker.ARROW, rgba)
        arrow.points = [Point(*start), Point(*end)]
        arrow.scale = Vector3(0.015, 0.035, 0.05)  # shaft dia, head dia, head length
        text = self._marker(mid + 1, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0))
        text.pose.position = Point(*(end + np.array([0.0, 0.0, 0.05])))
        text.scale.z = 0.06
        text.text = label
        return [arrow, text]

    def publish_markers(self, R, f_w):
        now = rospy.Time.now()
        if now - self.last_marker < self.marker_period:
            return
        self.last_marker = now
        # express everything in the link frame
        f_l = R.T @ f_w
        t_l = self.torque if self.frame == 'local' else R.T @ self.torque
        ms = []
        pt = self._marker(0, Marker.SPHERE, (1.0, 1.0, 0.0, 1.0))
        pt.pose.position = Point(*self.point)
        pt.scale = Vector3(0.03, 0.03, 0.03)
        ms.append(pt)
        if np.linalg.norm(f_l) > 1e-9:
            ms += self._arrow_with_text(1, self.point, f_l, FORCE_SCALE, (1.0, 0.2, 0.2, 1.0),
                                        'F %.2f N' % np.linalg.norm(f_l))
        if np.linalg.norm(t_l) > 1e-9:
            ms += self._arrow_with_text(3, self.com, t_l, TORQUE_SCALE, (0.2, 0.6, 1.0, 1.0),
                                        'T %.2f Nm' % np.linalg.norm(t_l))
        self.marker_pub.publish(MarkerArray(markers=ms))

    def clear_markers(self):
        m = Marker()
        m.action = Marker.DELETEALL
        m.ns = 'apply_wrench'
        self.marker_pub.publish(MarkerArray(markers=[m]))

    def link_rotation(self):
        p = self.state_srv(link_name=self.link, reference_frame='world').link_state.pose
        q = [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
        return tft.quaternion_matrix(q)[:3, :3]

    def world_wrench_at_com(self, R):
        if self.frame == 'local':
            f_w, t_w = R @ self.force, R @ self.torque
        else:
            f_w, t_w = self.force, self.torque
        r_w = R @ self.arm
        return f_w, t_w + np.cross(r_w, f_w)

    def apply_once(self):
        R = self.link_rotation()
        f_w, t_w = self.world_wrench_at_com(R)
        self.publish_markers(R, f_w)
        self.clear()
        res = self.apply_srv(
            body_name=self.link,
            reference_frame='world',
            reference_point=Point(0.0, 0.0, 0.0),
            wrench=make_wrench(f_w, t_w),
            start_time=rospy.Time(0),       # now
            duration=rospy.Duration(-1.0),  # until cleared
        )
        if not res.success:
            rospy.logwarn('apply_body_wrench failed: %s', res.status_message)

    def run(self):
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo('applying F=%s N, T=%s Nm (%s frame) on %s at %s, duration %s',
                      self.force.tolist(), self.torque.tolist(), self.frame, self.link,
                      'CoM' if not self.arm.any() else 'CoM + %s' % np.round(self.arm, 4).tolist(),
                      'inf' if self.duration < 0 else '%.2f s' % self.duration)

        t_start = rospy.Time.now()
        r = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            if self.duration >= 0 and (rospy.Time.now() - t_start).to_sec() >= self.duration:
                rospy.loginfo('done')
                break
            try:
                self.apply_once()
            except rospy.ServiceException as e:
                if rospy.is_shutdown():
                    break
                rospy.logwarn('service call failed: %s', e)
            try:
                r.sleep()
            except rospy.ROSInterruptException:
                break
        self.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--link', default=LINK, help='gazebo link name, e.g. dragon::link1')
    parser.add_argument('--force', type=float, nargs=3, default=FORCE, metavar=('FX', 'FY', 'FZ'))
    parser.add_argument('--torque', type=float, nargs=3, default=TORQUE, metavar=('TX', 'TY', 'TZ'))
    parser.add_argument('--frame', choices=['world', 'local'], default=FRAME)
    parser.add_argument('--point', type=float, nargs=3, default=POINT, metavar=('PX', 'PY', 'PZ'),
                        help='application point in link frame [m]')
    parser.add_argument('--com', action='store_true', help='apply at CoM (ignore --point / POINT)')
    parser.add_argument('--rate', type=float, default=RATE, help='update rate [Hz]')
    parser.add_argument('--marker-frame', default=MARKER_FRAME, help='TF frame of the link for RViz markers')
    parser.add_argument('--duration', type=float, default=DURATION, help='sim-time seconds, <0 = until Ctrl-C')
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node('apply_wrench', anonymous=True)
    point = None if args.com else args.point
    WrenchApplier(args.link, args.force, args.torque, args.frame, point, args.rate, args.duration,
                  args.marker_frame).run()


if __name__ == '__main__':
    main()
