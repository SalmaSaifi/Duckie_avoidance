#!/usr/bin/env python3
"""
Object Detection Node with Braitenberg Avoidance.

This node combines YOLO object detection with Braitenberg avoidance:
1. YOLO detects duckies and provides bounding boxes
2. If duckie in critical zone -> create WHITE mask from bounding boxes
3. Feed mask to Braitenberg matrices to compute motor commands
4. Publish (v, omega) to robot

BUG FIX: Explicit omega=0 reset when returning to CRUISE mode to prevent drift.
DEBUG: Saves original image and binary mask to /tmp/braitenberg_debug/ when avoiding.
"""

import cv2
import numpy as np
import rospy
import os
from datetime import datetime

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


class ObjectDetectionNode(DTROS):
    """
    Fusion Agent combining YOLO detection with Braitenberg avoidance.
    """
    
    def __init__(self, node_name):
        super(ObjectDetectionNode, self).__init__(node_name=node_name, node_type=NodeType.PERCEPTION)
        self.initialized = False
        self.log("Initializing with YOLO + Braitenberg Fusion!")
        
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
        self.v_avoid = 0.25  # Speed during avoidance
        self.gain_omega = 4.0  # Braitenberg omega gain
        self._debug = rospy.get_param("~debug", False)
        
        # === Debug image saving ===
        self.save_debug_images = True  # Enable debug image saving
        # Try multiple paths - /tmp/duckietown is usually persisted
        possible_paths = [
            "/tmp/duckietown/debug_images",
            "/data/debug_images",
            "/tmp/braitenberg_debug"
        ]
        self.debug_dir = None
        for path in possible_paths:
            try:
                os.makedirs(path, exist_ok=True)
                # Test write permission
                test_file = os.path.join(path, ".test")
                with open(test_file, 'w') as f:
                    f.write("test")
                os.remove(test_file)
                self.debug_dir = path
                self.log(f"Debug images will be saved to: {path}")
                break
            except Exception as e:
                self.log(f"Cannot use {path}: {e}")
        
        if self.debug_dir is None:
            self.debug_dir = "/tmp/braitenberg_debug"
            os.makedirs(self.debug_dir, exist_ok=True)
            self.log(f"Fallback debug dir: {self.debug_dir}")
        
        self.debug_image_counter = 0
        
        # === YOLO Model ===
        aido_eval = rospy.get_param("~AIDO_eval", False)
        self.log("AIDO EVAL VAR: " + str(aido_eval))
        self.log("Loading YOLO model...")
        self.model_wrapper = Wrapper(aido_eval)
        self.log("YOLO model loaded!")
        
        # === State ===
        self.state = "CRUISE"  # CRUISE or AVOID
        self.prev_state = "CRUISE"  # Track previous state for transition detection
        self.frame_id = 0
        self.last_v = self.v_cruise
        self.last_omega = 0.0
        
        # === Braitenberg Matrices (initialized on first image) ===
        self.motor_left_matrix = None
        self.motor_right_matrix = None
        self.image_shape = None
        
        self.initialized = True
        self.log("Initialized with YOLO + Braitenberg Fusion!")
        self.log(f"Debug images will be saved to: {self.debug_dir}")
    
    def _init_debug_dir(self):
        """Create debug directory if it doesn't exist."""
        try:
            os.makedirs(self.debug_dir, exist_ok=True)
            self.log(f"Debug directory ready: {self.debug_dir}")
        except Exception as e:
            self.logerr(f"Could not create debug directory: {e}")
            self.save_debug_images = False
    
    def cb_episode_start(self, msg):
        """Reset state on new episode."""
        self.state = "CRUISE"
        self.prev_state = "CRUISE"
        self.last_v = self.v_cruise
        self.last_omega = 0.0  # EXPLICIT RESET
        self.debug_image_counter = 0
        self.log("Episode started - RESET to CRUISE mode (omega=0)")
    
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
        
        # Save previous state for transition detection
        self.prev_state = self.state
        
        # Decide mode and compute commands
        if len(critical_bboxes) > 0:
            # AVOID mode: Use Braitenberg on WHITE mask
            self.state = "AVOID"
            v, omega, mask = self._braitenberg_control(critical_bboxes, H, W)
            self.last_v = v
            self.last_omega = omega
            self.log(f"BRAITENBERG: v={v:.2f}, omega={omega:.2f}")
            
            # Save debug images when avoiding
            if self.save_debug_images:
                self._save_debug_images(rgb, mask)
        else:
            # CRUISE mode: Go straight with EXPLICIT omega=0
            self.state = "CRUISE"
            self.last_v = self.v_cruise
            self.last_omega = 0.0  # <<<< EXPLICIT RESET TO ZERO - FIX FOR DRIFT
            
            # Log transition from AVOID to CRUISE
            if self.prev_state == "AVOID":
                self.log("TRANSITION: AVOID -> CRUISE | omega RESET to 0.0")
        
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
        
        Returns:
            tuple: (v, omega, mask) - velocity, angular velocity, and the binary mask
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
        # v = constant avoid speed (keep moving forward)
        # omega = difference between left and right signals
        v = self.v_avoid
        omega = (left_norm - right_norm) * self.gain_omega
        
        # Clamp omega to reasonable range
        omega = np.clip(omega, -4.0, 4.0)
        
        return v, omega, mask
    
    def _save_debug_images(self, rgb_image, mask):
        """
        Save debug images to disk for analysis.
        
        Saves:
        - Original RGB image received by Braitenberg
        - Binary mask (black background + white bounding boxes)
        """
        try:
            self.debug_image_counter += 1
            timestamp = datetime.now().strftime("%H%M%S_%f")[:-3]  # HHmmss_mmm
            
            # Convert RGB to BGR for cv2.imwrite
            bgr_image = rgb_image[..., ::-1]
            
            # Save original image
            original_path = os.path.join(
                self.debug_dir, 
                f"debug_{self.debug_image_counter:04d}_{timestamp}_original.jpg"
            )
            cv2.imwrite(original_path, bgr_image)
            
            # Save binary mask
            mask_path = os.path.join(
                self.debug_dir, 
                f"debug_{self.debug_image_counter:04d}_{timestamp}_mask.jpg"
            )
            cv2.imwrite(mask_path, mask)
            
            # Log every 10th save to avoid spam
            if self.debug_image_counter % 10 == 1:
                self.log(f"Debug images saved: {original_path}")
                
        except Exception as e:
            self.logerr(f"Failed to save debug images: {e}")
    
    def _publish_cmd(self, v, omega, header):
        """Publish velocity command to robot."""
        msg = Twist2DStamped()
        msg.header = header
        msg.v = float(v)
        msg.omega = float(omega)
        self.pub_car_cmd.publish(msg)
    
    def _publish_debug_image(self, rgb, all_bboxes, critical_bboxes, H, W):
        """Publish debug visualization image."""
        debug_img = rgb.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        
        # Draw critical zone line (at H/2)
        critical_y = H // 2
        cv2.line(debug_img, (0, critical_y), (W, critical_y), (255, 0, 255), 2)
        cv2.putText(debug_img, "CRITICAL ZONE", (10, critical_y + 20), font, 0.5, (255, 0, 255), 1)
        
        # Draw all detections in yellow
        for bbox in all_bboxes:
            x1, y1, x2, y2 = map(int, bbox)
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 255, 255), 2)
        
        # Highlight critical detections in red
        for bbox in critical_bboxes:
            x1, y1, x2, y2 = map(int, bbox)
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 0, 255), 3)
        
        # State text - show which algorithm is active
        if self.state == "AVOID":
            state_label = "AVOID (Braitenberg)"
            state_color = (0, 0, 255)  # Red
        else:
            state_label = "CRUISE (YOLO surveillance)"
            state_color = (0, 255, 0)  # Green
        
        cv2.putText(debug_img, f"State: {state_label}", (10, 30), font, 0.8, state_color, 2)
        cv2.putText(debug_img, f"v={self.last_v:.2f} omega={self.last_omega:.2f}", (10, 60), font, 0.7, (255, 255, 255), 2)
        
        # Show explicit omega=0 message when in CRUISE
        if self.state == "CRUISE":
            cv2.putText(debug_img, "STRAIGHT (omega=0)", (10, 90), font, 0.6, (0, 255, 0), 2)
        
        # Convert to BGR and publish
        bgr = debug_img[..., ::-1]
        msg = self.bridge.cv2_to_compressed_imgmsg(bgr)
        self.pub_detections_image.publish(msg)


if __name__ == "__main__":
    node = ObjectDetectionNode(node_name="object_detection_node")
    rospy.spin()
