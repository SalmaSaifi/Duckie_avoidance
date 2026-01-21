from typing import Tuple


def DT_TOKEN() -> str:
    # TODO: change this to your duckietown token
    dt_token = "dt1-DHcEZkb4F7AbsdjUR5qtPW3Zi4Zy7fEsiNnMcW83M3yNHmEC-43dzqWFnWd8KBa1yev1g3UKnzVxZkkTbfj2yBySE7cevMnGxSbGsCv7BhgtkDEkqs8"
    return dt_token


def MODEL_NAME() -> str:
    # Model name for YOLO (uploaded via Google Colab)
    return "yolov5n"


def NUMBER_FRAMES_SKIPPED() -> int:
    """
    Number of frames to skip between YOLO detections.
    Higher = less CPU but slower reaction.
    0 = detect every frame
    """
    return 1


def filter_by_classes(pred_class: int) -> bool:
    """
    Filter detections by class.
    
    | Object    | ID    |
    | ---       | ---   |
    | Duckie    | 0     |
    | Cone      | 1     |
    | Truck     | 2     |
    | Bus       | 3     |
    
    Returns True only for duckies (class 0).
    """
    return pred_class == 0


def filter_by_scores(score: float) -> bool:
    """
    Filter detections by confidence score.
    Accept detections with > 30% confidence.
    """
    return score > 0.3


def filter_by_bboxes(bbox: Tuple[int, int, int, int]) -> bool:
    """
    Filter detections by bounding box size.
    Ignore very small detections (object too far).
    
    Args:
        bbox: (x1, y1, x2, y2) format
    """
    x1, y1, x2, y2 = bbox
    area = (x2 - x1) * (y2 - y1)
    
    # Minimum area threshold
    return area > 300
