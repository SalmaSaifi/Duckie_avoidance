#!/usr/bin/env python3
"""
Fusion Agent Node: YOLO Detection + Braitenberg Avoidance.

This node combines YOLO object detection with Braitenberg avoidance behavior.
- CRUISE mode: Robot advances normally while YOLO monitors for duckies
- AVOID mode: When duckie is in critical zone (bottom 1/2), Braitenberg takes control

Pipeline:
1. YOLO detects duckies and provides bounding boxes
2. If duckie in critical zone -> create WHITE mask from bounding boxes
3. Feed mask to Braitenberg matrices to compute motor commands
4. Publish (v, omega) to robot
"""

import cv2
import numpy as np
import rospy

from duckietown.dtros import DTROS, NodeType, TopicType
from duckietown_msgs.msg import Twist2DStamped, EpisodeStart
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage

from nn_model.constants import IMAGE_SIZE
from nn_model.model import Wrapper

from solution.integration_activity import (
    NUMBER_FRAMES_SKIPPED,
    filter_by_classes,
    filter_by_scores,
    filter_by_bboxes,
)
from solution.preprocessing import create_white_mask, is_in_critical_zone
from solution.connections import get_motor_left_matrix, get_motor_right_matrix


class FusionAgentNode(DTROS):
    """
    Fusion Agent combining YOLO detection with Braitenberg avoidance.
    """
    
    def __init__(self, node_name):
        super(FusionAgentNode, self).__init__(node_name=node_name, node_type=NodeType.PERCEPTION)
        self.initialized = False
        self.log("Initializing FusionAgentNode (YOLO + Braitenberg)...")
        
        self.veh = rospy.get_namespace().strip("/")
        
        # === Publishers ===
        car_cmd_topic = f"/{self.veh}/joy_mapper_node/car_cmd"
        self.pub_car_cmd = rospy.Publisher(
            car_cmd_topic,
            Twist2DStamped,
            queue_size=1,
            dt_topic_type=TopicType.CONTROL
        )
        
        self.pub_detections_image = rospy.Publisher(
            "~image/compressed",
            CompressedImage,
            queue_size=1,
            dt_topic_type=TopicType.DEBUG
        )
        
        # === Subscribers ===
        rospy.Subscriber(
            f"/{self.veh}/episode_start",
            EpisodeStart,
            self.cb_episode_start,
            queue_size=1
        )
        
        self.sub_image = rospy.Subscriber(
            f"/{self.veh}/camera_node/image/compressed",
            CompressedImage,
            self.image_cb,
            buff_size=10000000,
            queue_size=1,
        )
        
        self.bridge = CvBridge()
        
        # === Parameters ===
        self.v_cruise = rospy.get_param("~speed", 0.4)
        self.v_avoid = rospy.get_param("~avoid_speed", 0.25)
        self.gain_omega = rospy.get_param("~gain_omega", 8.0)
        self._debug = rospy.get_param("~debug", False)
        
        # === YOLO Model ===
        aido_eval = rospy.get_param("~AIDO_eval", False)
        self.log("AIDO EVAL VAR: " + str(aido_eval))
        self.log("Loading YOLO model...")
        self.model_wrapper = Wrapper(aido_eval)
        self.log("YOLO model loaded!")
        
        # === State ===
        self.state = "CRUISE"  # CRUISE or AVOID
        self.frame_id = 0
        self.last_v = self.v_cruise
        self.last_omega = 0.0
        
        # === Braitenberg Matrices (will be initialized on first image) ===
        self.motor_left_matrix = None
        self.motor_right_matrix = None
        self.image_shape = None
        
        self.initialized = True
        self.log("FusionAgentNode initialized! Mode: YOLO + Braitenberg")
    
    def cb_episode_start(self, msg):
        """Reset state on new episode."""
        self.state = "CRUISE"
        self.last_v = self.v_cruise
        self.last_omega = 0.0
        self.log("Episode started - reset to CRUISE mode")
    
    def _init_braitenberg_matrices(self, shape):
        """Initialize Braitenberg matrices for given image shape."""
        if self.image_shape != shape:
            self.image_shape = shape
            self.motor_left_matrix = get_motor_left_matrix(shape)
            self.motor_right_matrix = get_motor_right_matrix(shape)
            self.log(f"Braitenberg matrices initialized for shape {shape}")
    
    def image_cb(self, image_msg):
        """Main callback for processing camera images."""
        if not self.initialized:
            return
        
        # Frame skipping for performance
        self.frame_id += 1
        self.frame_id = self.frame_id % (1 + NUMBER_FRAMES_SKIPPED())
        if self.frame_id != 0:
            # Continue with last command
            self._publish_cmd(self.last_v, self.last_omega, image_msg.header)
            return
        
        # Decode image
        try:
            bgr = self.bridge.compressed_imgmsg_to_cv2(image_msg)
        except ValueError as e:
            self.logerr(f"Could not decode image: {e}")
            return
        
        rgb = bgr[..., ::-1]
        H, W = rgb.shape[:2]
        
        # Initialize Braitenberg matrices if needed
        self._init_braitenberg_matrices((H, W))
        
        # Resize for YOLO
        rgb_resized = cv2.resize(rgb, (IMAGE_SIZE, IMAGE_SIZE))
        
        # Run YOLO detection
        bboxes, classes, scores = self.model_wrapper.predict(rgb_resized)
        
        # Filter and scale detections
        critical_bboxes = []
        all_bboxes = []
        
        for bbox, cls, score in zip(bboxes, classes, scores):
            # Apply filters
            if not filter_by_classes(int(cls)):
                continue
            if not filter_by_scores(float(score)):
                continue
            if not filter_by_bboxes(tuple(map(int, bbox))):
                continue
            
            # Scale bbox to original image size
            scale_x = W / IMAGE_SIZE
            scale_y = H / IMAGE_SIZE
            scaled_bbox = [
                bbox[0] * scale_x,
                bbox[1] * scale_y,
                bbox[2] * scale_x,
                bbox[3] * scale_y
            ]
            all_bboxes.append(scaled_bbox)
            
            # Check if in critical zone (bottom 1/2)
            if is_in_critical_zone(scaled_bbox, H):
                critical_bboxes.append(scaled_bbox)
        
        # Decide mode and compute commands
        if len(critical_bboxes) > 0:
            # AVOID mode: Use Braitenberg on WHITE mask
            self.state = "AVOID"
            v, omega = self._braitenberg_control(critical_bboxes, H, W)
            self.last_v = v
            self.last_omega = omega
        else:
            # CRUISE mode: Go straight
            self.state = "CRUISE"
            self.last_v = self.v_cruise
            self.last_omega = 0.0
        
        # Publish command
        self._publish_cmd(self.last_v, self.last_omega, image_msg.header)
        
        # Debug visualization
        if self._debug:
            self._publish_debug_image(rgb, all_bboxes, critical_bboxes, H, W)
    
    def _braitenberg_control(self, bboxes, H, W):
        """
        Compute motor commands using Braitenberg algorithm.
        
        1. Create WHITE mask from bounding boxes
        2. Multiply mask with motor matrices
        3. Compute differential drive (v, omega)
        """
        # Create WHITE mask from duckie bounding boxes
        mask = create_white_mask((H, W), bboxes)
        
        # Normalize mask to [0, 1]
        mask_norm = mask.astype(np.float32) / 255.0
        
        # Element-wise multiply with motor matrices and sum
        left_signal = np.sum(mask_norm * self.motor_left_matrix)
        right_signal = np.sum(mask_norm * self.motor_right_matrix)
        
        # Normalize by total white area
        total_white = max(np.sum(mask_norm), 1.0)
        left_norm = left_signal / total_white
        right_norm = right_signal / total_white
        
        # Differential drive conversion
        # v = average of both motors (keep moving forward)
        # omega = difference (steering)
        v = self.v_avoid
        omega = (left_norm - right_norm) * self.gain_omega
        
        # Clamp omega to reasonable range
        omega = np.clip(omega, -8.0, 8.0)
        
        return v, omega
    
    def _publish_cmd(self, v, omega, header):
        """Publish velocity command to robot."""
        msg = Twist2DStamped()
        msg.header = header
        msg.v = v
        msg.omega = omega
        self.pub_car_cmd.publish(msg)
    
    def _publish_debug_image(self, rgb, all_bboxes, critical_bboxes, H, W):
        """Publish debug visualization image."""
        debug_img = rgb.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        
        # Draw critical zone line (at H/2)
        cv2.line(debug_img, (0, H // 2), (W, H // 2), (255, 0, 255), 2)
        cv2.putText(debug_img, "CRITICAL ZONE", (10, H // 2 + 20), font, 0.5, (255, 0, 255), 1)
        
        # Draw all detections in yellow
        for bbox in all_bboxes:
            x1, y1, x2, y2 = map(int, bbox)
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 255, 255), 2)
        
        # Highlight critical detections in red
        for bbox in critical_bboxes:
            x1, y1, x2, y2 = map(int, bbox)
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 0, 255), 3)
        
        # State text
        state_color = (0, 0, 255) if self.state == "AVOID" else (0, 255, 0)
        cv2.putText(debug_img, f"State: {self.state}", (10, 30), font, 1, state_color, 2)
        cv2.putText(debug_img, f"v={self.last_v:.2f} w={self.last_omega:.2f}", (10, 60), font, 0.7, (255, 255, 255), 2)
        
        # Convert to BGR and publish
        bgr = debug_img[..., ::-1]
        msg = self.bridge.cv2_to_compressed_imgmsg(bgr)
        self.pub_detections_image.publish(msg)


if __name__ == "__main__":
    node = FusionAgentNode(node_name="fusion_node")
    rospy.spin()
