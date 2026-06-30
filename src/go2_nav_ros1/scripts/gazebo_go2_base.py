#!/usr/bin/env python3
import math
import threading
import time

import rospy
import tf
import tf2_ros
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion, TransformStamped, Twist
from gazebo_msgs.srv import GetModelState, GetModelStateRequest, SetModelState, SetModelStateRequest
from nav_msgs.msg import Odometry
from unitree_legged_msgs.msg import MotorCmd

MOTOR_MODE_PMSM = 0x0A
GAIT_FREQUENCY = 2.0


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * (q.z * q.z))


class GazeboGo2Base:
    def __init__(self):
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.model_name = rospy.get_param("~model_name", "go2_gazebo")
        self.publish_tf = rospy.get_param("~publish_tf", True)
        self.rate = rospy.get_param("~rate", 50.0)
        self.cmd_timeout = rospy.Duration(rospy.get_param("~cmd_timeout", 0.5))

        self.max_linear_x = abs(rospy.get_param("~max_linear_x", 0.6))
        self.max_linear_y = abs(rospy.get_param("~max_linear_y", 0.3))
        self.max_angular_z = abs(rospy.get_param("~max_angular_z", 1.0))
        self.model_z = rospy.get_param("~model_z", 0.38)

        self.lock = threading.Lock()
        self.cmd = Twist()
        self.last_cmd_time = rospy.Time.now()

        self.x = rospy.get_param("~initial_x", 0.0)
        self.y = rospy.get_param("~initial_y", 0.0)
        self.yaw = rospy.get_param("~initial_yaw", 0.0)

        self.gait_phase = 0.0
        self.last_mono = time.monotonic()

        self.motor_pubs = self._make_motor_publishers()
        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        self.set_model_state = None
        self.get_model_state = None
        self.model_ready = False

        self._connect_gazebo_services()
        self._wait_for_model()

        rospy.Subscriber(self.cmd_topic, Twist, self.cmd_cb, queue_size=1)
        rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, self.initial_pose_cb, queue_size=1)
        self.cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=1)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate), self.timer_cb)
        rospy.loginfo("gazebo_go2_base listening on %s", self.cmd_topic)

    def _make_motor_publishers(self):
        controllers = [
            "FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf",
            "RR_hip", "RR_thigh", "RR_calf", "RL_hip", "RL_thigh", "RL_calf",
        ]
        pubs = {}
        for ctrl in controllers:
            topic = "/%s/%s_controller/command" % (self.model_name, ctrl)
            pubs[ctrl] = rospy.Publisher(topic, MotorCmd, queue_size=1)
        return pubs

    def _connect_gazebo_services(self):
        try:
            rospy.wait_for_service("/gazebo/set_model_state", timeout=10.0)
            rospy.wait_for_service("/gazebo/get_model_state", timeout=10.0)
            self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
            self.get_model_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
            rospy.loginfo("Connected to Gazebo services")
        except rospy.ROSException as exc:
            rospy.logwarn("Gazebo services: %s", exc)

    def _wait_for_model(self):
        if self.get_model_state is None:
            return
        rospy.sleep(3.0)
        timeout = rospy.Duration(15.0)
        start = rospy.Time.now()
        while rospy.Time.now() - start < timeout and not rospy.is_shutdown():
            try:
                req = GetModelStateRequest()
                req.model_name = self.model_name
                resp = self.get_model_state(req)
                if resp.success:
                    self.model_ready = True
                    self.x = resp.pose.position.x
                    self.y = resp.pose.position.y
                    self.yaw = yaw_from_quaternion(resp.pose.orientation)
                    rospy.loginfo("Model ready at (%.2f, %.2f)", self.x, self.y)
                    return
                rospy.sleep(0.5)
            except rospy.ServiceException:
                rospy.sleep(0.5)
        rospy.logwarn("Timed out waiting for model %s", self.model_name)

    def _read_gazebo_pose(self):
        if not self.model_ready or self.get_model_state is None:
            return False
        try:
            req = GetModelStateRequest()
            req.model_name = self.model_name
            resp = self.get_model_state(req)
            if resp.success:
                self.x = resp.pose.position.x
                self.y = resp.pose.position.y
                self.yaw = yaw_from_quaternion(resp.pose.orientation)
                return True
        except rospy.ServiceException:
            pass
        return False

    def initial_pose_cb(self, msg):
        if not self.model_ready or self.set_model_state is None:
            return
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self._set_model_pose()
        self.cancel_pub.publish(GoalID())
        rospy.loginfo("Initial pose set: (%.2f, %.2f, %.2f), goal cancelled", self.x, self.y, self.yaw)

    def cmd_cb(self, msg):
        limited = Twist()
        limited.linear.x = max(-self.max_linear_x, min(self.max_linear_x, msg.linear.x))
        limited.linear.y = max(-self.max_linear_y, min(self.max_linear_y, msg.linear.y))
        limited.angular.z = max(-self.max_angular_z, min(self.max_angular_z, msg.angular.z))
        with self.lock:
            self.cmd = limited
            self.last_cmd_time = rospy.Time.now()

    def timer_cb(self, _event):
        if rospy.is_shutdown():
            return

        now = rospy.Time.now()
        dt = min(0.1, max(0.0, time.monotonic() - self.last_mono))
        self.last_mono = time.monotonic()

        with self.lock:
            cmd = self.cmd
            if now - self.last_cmd_time > self.cmd_timeout:
                cmd = Twist()

        moving = abs(cmd.linear.x) > 0.01 or abs(cmd.linear.y) > 0.01 or abs(cmd.angular.z) > 0.05

        self._publish_gait(dt, moving, cmd)

        if self.model_ready and self.set_model_state is not None:
            if moving:
                self._step_and_sync(cmd)
            else:
                self._set_model_pose()

        quat = tf.transformations.quaternion_from_euler(0.0, 0.0, self.yaw)
        self.publish_odom(now, quat, cmd)
        if self.publish_tf:
            self.publish_transform(now, quat)

    def _step_and_sync(self, cmd):
        self._read_gazebo_pose()
        dt = 1.0 / self.rate
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (cos_yaw * cmd.linear.x - sin_yaw * cmd.linear.y) * dt
        self.y += (sin_yaw * cmd.linear.x + cos_yaw * cmd.linear.y) * dt
        self.yaw += cmd.angular.z * dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        self._set_model_pose()

    def _set_model_pose(self):
        try:
            req = SetModelStateRequest()
            req.model_state.model_name = self.model_name
            req.model_state.pose.position.x = self.x
            req.model_state.pose.position.y = self.y
            req.model_state.pose.position.z = self.model_z
            q = tf.transformations.quaternion_from_euler(0.0, 0.0, self.yaw)
            req.model_state.pose.orientation.x = q[0]
            req.model_state.pose.orientation.y = q[1]
            req.model_state.pose.orientation.z = q[2]
            req.model_state.pose.orientation.w = q[3]
            req.model_state.reference_frame = "world"
            self.set_model_state(req)
        except rospy.ServiceException:
            pass

    def _publish_gait(self, dt, moving, cmd):
        if moving:
            self.gait_phase = (self.gait_phase + dt * GAIT_FREQUENCY * 2.0 * math.pi) % (2.0 * math.pi)
        stand = {"hip": 0.0, "thigh": 0.67, "calf": -1.30}
        phase_offsets = {"FR": 0.0, "FL": math.pi, "RR": math.pi, "RL": 0.0}
        lateral = {"FR": -1.0, "FL": 1.0, "RR": -1.0, "RL": 1.0}
        for leg in ("FR", "FL", "RR", "RL"):
            if moving:
                phase = self.gait_phase + phase_offsets[leg]
                swing = math.sin(phase)
                lift = max(0.0, swing)
                hip = 0.045 * lateral[leg] * math.sin(phase + math.pi / 2.0)
                thigh = stand["thigh"] + 0.23 * swing + 0.04 * lift
                calf = stand["calf"] - 0.18 * swing + 0.16 * lift
                if abs(cmd.angular.z) > 0.05:
                    hip += 0.06 * (1.0 if cmd.angular.z > 0 else -1.0)
            else:
                hip, thigh, calf = stand["hip"], stand["thigh"], stand["calf"]
            self._publish_motor("%s_hip" % leg, hip, 70.0, 3.0)
            self._publish_motor("%s_thigh" % leg, thigh, 180.0, 8.0)
            self._publish_motor("%s_calf" % leg, calf, 300.0, 15.0)

    def _publish_motor(self, name, position, kp, kd):
        pub = self.motor_pubs.get(name)
        if pub is None:
            return
        cmd = MotorCmd()
        cmd.mode = MOTOR_MODE_PMSM
        cmd.q = position
        cmd.dq = 0.0
        cmd.tau = 0.0
        cmd.Kp = kp
        cmd.Kd = kd
        pub.publish(cmd)

    def publish_odom(self, stamp, quat, cmd):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = Quaternion(quat[0], quat[1], quat[2], quat[3])
        msg.twist.twist = cmd
        msg.pose.covariance[0] = 0.02
        msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.05
        msg.twist.covariance[0] = 0.05
        msg.twist.covariance[7] = 0.05
        msg.twist.covariance[35] = 0.10
        self.odom_pub.publish(msg)

    def publish_transform(self, stamp, quat):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.x = quat[0]
        transform.transform.rotation.y = quat[1]
        transform.transform.rotation.z = quat[2]
        transform.transform.rotation.w = quat[3]
        self.tf_broadcaster.sendTransform(transform)


def main():
    rospy.init_node("gazebo_go2_base")
    GazeboGo2Base()
    rospy.spin()


if __name__ == "__main__":
    main()
