#!/usr/bin/env python

import rospy
import rosservice
from typing import List
from std_msgs.msg import Bool
from threading import Thread, Lock
from nexus_action_service_definition.srv import pause, pauseRequest
from nexus_action_service_definition.srv import purge, purgeRequest


class WeedingManager(Thread):
    def __init__(self) -> None:
        Thread.__init__(self)
        self.lock = Lock()
        self._prev_state: Bool = Bool(False)
        self._is_over_crop: bool = False
        self._is_teleop: bool = False
        self._arms_service_names: List[str] = [
            "/nexus/left_delta_pause_weeding",
            "/nexus/mid_delta_pause_weeding",
            "/nexus/right_delta_pause_weeding"
        ]
        self._slam_service_names: List[str] = [
            "/nexus/pause_detections/left",
            "/nexus/pause_detections/mid",
            "/nexus/pause_detections/right"
        ]
        rospy.Subscriber("is_over_crop", Bool, self._over_crop_cb)
        rospy.Subscriber("outphase_steering", Bool, self._teleop_cb)
        self._weeding_state_pub = rospy.Publisher("weeding_state", Bool, latch=True)
        self._weeding_state_pub.publish(Bool(False))

        self.left_pause_weeding_client = rospy.ServiceProxy('/nexus/left_delta_pause_weeding', pause)
        self.mid_pause_weeding_client = rospy.ServiceProxy('/nexus/mid_delta_pause_weeding', pause)
        self.right_pause_weeding_client = rospy.ServiceProxy('/nexus/right_delta_pause_weeding', pause)

        self.left_pause_detections_client = rospy.ServiceProxy('/nexus/pause_detections/left', pause)
        self.mid_pause_detections_client = rospy.ServiceProxy('/nexus/pause_detections/mid', pause)
        self.right_pause_detections_client = rospy.ServiceProxy('/nexus/pause_detections/right', pause)

        self.left_weed_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/left/weed', purge)
        self.mid_weed_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/mid/weed', purge)
        self.right_weed_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/right/weed', purge)

        self.left_crop_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/left/crop', purge)
        self.mid_crop_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/mid/crop', purge)
        self.right_crop_purge_client = rospy.ServiceProxy('/nexus/reset_particle_filter/right/crop', purge)

        self.left_pp_checker_client = rospy.ServiceProxy('/nexus/left_reset_previous_point_checker', purge)
        self.mid_pp_checker_client = rospy.ServiceProxy('/nexus/mid_reset_previous_point_checker', purge)
        self.right_pp_checker_client = rospy.ServiceProxy('/nexus/right_reset_previous_point_checker', purge)

        self.purge_data_client = rospy.ServiceProxy('/nexus/purge_data', purge)

        self._bed_frame_default: Bool = False
        self.bed_frame_state_sub = rospy.Subscriber("is_bed_frame_default", Bool, self._bed_state_cb)

        rospy.on_shutdown(self._on_shutdown)

    def _over_crop_cb(self, msg: Bool) -> None:
        with self.lock:
            self._is_over_crop = msg.data

    def _teleop_cb(self, msg: Bool) -> None:
        with self.lock:
            self._is_teleop = msg.data

    def _bed_state_cb(self, msg: Bool) -> None:
        with self.lock:
            self._bed_frame_default = msg.data

    def purge(self):
        req = purgeRequest()
        service_list = rosservice.get_service_list()
        if "/nexus/reset_particle_filter/left/weed" in service_list:
            self.left_weed_purge_client(req)
        if "/nexus/reset_particle_filter/mid/weed" in service_list:
            self.mid_weed_purge_client(req)
        if "/nexus/reset_particle_filter/right/weed" in service_list:
            self.right_weed_purge_client(req)
        if "/nexus/reset_particle_filter/left/crop" in service_list:
            self.left_crop_purge_client(req)
        if "/nexus/reset_particle_filter/mid/crop" in service_list:
            self.mid_crop_purge_client(req)
        if "/nexus/reset_particle_filter/right/crop" in service_list:
            self.right_crop_purge_client(req)
        if "/nexus/left_reset_previous_point_checker" in service_list:
            self.left_pp_checker_client(req)
        if "/nexus/mid_reset_previous_point_checker" in service_list:
            self.mid_pp_checker_client(req)
        if "/nexus/right_reset_previous_point_checker" in service_list:
            self.right_pp_checker_client(req)
        if "/nexus/purge_data" in service_list:
            self.purge_data_client(req)

    def toggle_weeding(self, pause_weeding_state):
        req = pauseRequest()
        req.pause = pause_weeding_state
        service_list = rosservice.get_service_list()
        if "/nexus/left_delta_pause_weeding" in service_list:
            self.left_pause_weeding_client(req)
        if "/nexus/right_delta_pause_weeding" in service_list:
            self.right_pause_weeding_client(req)
        if "/nexus/mid_delta_pause_weeding" in service_list:
            self.mid_pause_weeding_client(req)
        if "/nexus/pause_detections/left" in service_list:
            self.left_pause_detections_client(req)
        if "/nexus/pause_detections/mid" in service_list:
            self.mid_pause_detections_client(req)
        if "/nexus/pause_detections/right" in service_list:
            self.right_pause_detections_client(req)
        if not pause_weeding_state:
            self.purge()

    def run(self) -> None:
        rate = rospy.Rate(5)
        while True:
            service_list = rosservice.get_service_list()
            arms_active = any(x in service_list for x in self._arms_service_names)
            slam_active = any(x in service_list for x in self._slam_service_names)
            state: Bool = Bool()
            with self.lock:
                state.data = arms_active and slam_active and self._is_over_crop and self._bed_frame_default and not self._is_teleop
            if self._prev_state != state:
                self._weeding_state_pub.publish(state)
                self._prev_state = state
                self.toggle_weeding(not state.data)
            rate.sleep()

    def _on_shutdown(self) -> None:
        self._weeding_state_pub.publish(Bool(False))


if __name__ == '__main__':
    rospy.init_node('weeding_manager')
    weeding_manager: WeedingManager = WeedingManager()
    weeding_manager.start()
    rospy.spin()
