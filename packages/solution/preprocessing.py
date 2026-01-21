"""
Preprocessing module for FusionAgent.

Creates white masks from YOLO bounding boxes for Braitenberg processing.
"""

import numpy as np
from typing import List, Tuple


def create_white_mask(image_shape: Tuple[int, int], bboxes: List[List[float]]) -> np.ndarray:
    """
    Create a binary mask with white (255) rectangles where duckies are detected.
    
    Args:
        image_shape: (height, width) of the image
        bboxes: List of bounding boxes in format [x1, y1, x2, y2]
    
    Returns:
        np.ndarray: Binary mask with 255 for duckie areas, 0 elsewhere
    """
    H, W = image_shape[:2]
    mask = np.zeros((H, W), dtype=np.uint8)
    
    for bbox in bboxes:
        x1, y1, x2, y2 = map(int, bbox)
        # Clamp to image boundaries
        x1 = max(0, min(x1, W))
        x2 = max(0, min(x2, W))
        y1 = max(0, min(y1, H))
        y2 = max(0, min(y2, H))
        # Fill with white
        mask[y1:y2, x1:x2] = 255
    
    return mask


def is_in_critical_zone(bbox: List[float], image_height: int) -> bool:
    """
    Check if a bounding box is in the critical zone (bottom 1/3 of image).
    
    The critical zone is where the duckie is close enough to require avoidance.
    Image divided in 3: top 2/3 = safe, bottom 1/3 = critical
    
    Args:
        bbox: Bounding box [x1, y1, x2, y2]
        image_height: Height of the image
    
    Returns:
        bool: True if bbox bottom (y2) is in bottom 1/3 of image
    """
    _, _, _, y2 = bbox
    critical_y = (2 * image_height) / 3  # Top 2/3 is safe
    
    # Duckie is in critical zone if its bottom edge is below 2H/3
    return y2 > critical_y


def preprocess(image_rgb: np.ndarray) -> np.ndarray:
    """
    Default preprocessing - returns empty mask (no obstacles).
    Used when no YOLO detection is available.
    
    Args:
        image_rgb: Input RGB image
    
    Returns:
        np.ndarray: Zero mask (no obstacles detected)
    """
    return np.zeros((image_rgb.shape[0], image_rgb.shape[1]), dtype=np.uint8)
