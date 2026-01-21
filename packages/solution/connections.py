"""
Braitenberg motor connection matrices for duckie avoidance.

These matrices define how the white areas (detected duckies) in the mask
affect the left and right motor speeds.

Behavior:
- White on LEFT side of image -> increase RIGHT motor (turn right to avoid)
- White on RIGHT side of image -> increase LEFT motor (turn left to avoid)

Zone critique: le tiers inférieur de l'image (y > 2H/3)
"""

from typing import Tuple
import numpy as np


def get_motor_left_matrix(shape: Tuple[int, int]) -> np.ndarray:
    """
    Connection matrix for the LEFT motor.
    
    When white (duckie) is detected:
    - On the RIGHT side -> positive value -> accelerate left motor -> turn LEFT
    - On the LEFT side -> negative value -> slow left motor -> turn RIGHT
    
    Args:
        shape: (height, width) of the image
    
    Returns:
        np.ndarray: Weight matrix for left motor
    """
    H, W = shape
    res = np.zeros(shape, dtype=np.float32)
    
    # Critical zone is bottom 1/3 (starts at 2H/3)
    critical_zone_start = (2 * H) // 3
    mid_w = W // 2
    
    # Top 1/4 (far away): minimal response
    res[:critical_zone_start, :] = 0.1
    
    # Bottom 3/4 LEFT side (duckie on left): SLOW DOWN left motor to turn RIGHT
    res[critical_zone_start:, :mid_w] = -1.0
    
    # Bottom 3/4 RIGHT side (duckie on right): SPEED UP left motor to turn LEFT
    res[critical_zone_start:, mid_w:] = 0.8
    
    return res


def get_motor_right_matrix(shape: Tuple[int, int]) -> np.ndarray:
    """
    Connection matrix for the RIGHT motor.
    
    When white (duckie) is detected:
    - On the LEFT side -> positive value -> accelerate right motor -> turn RIGHT
    - On the RIGHT side -> negative value -> slow right motor -> turn LEFT
    
    Args:
        shape: (height, width) of the image
    
    Returns:
        np.ndarray: Weight matrix for right motor
    """
    H, W = shape
    res = np.zeros(shape, dtype=np.float32)
    
    # Critical zone is bottom 1/3 (starts at 2H/3)
    critical_zone_start = (2 * H) // 3
    mid_w = W // 2
    
    # Top 1/4 (far away): minimal response
    res[:critical_zone_start, :] = 0.1
    
    # Bottom 3/4 RIGHT side (duckie on right): SLOW DOWN right motor to turn LEFT
    res[critical_zone_start:, mid_w:] = -1.0
    
    # Bottom 3/4 LEFT side (duckie on left): SPEED UP right motor to turn RIGHT
    res[critical_zone_start:, :mid_w] = 0.8
    
    return res
