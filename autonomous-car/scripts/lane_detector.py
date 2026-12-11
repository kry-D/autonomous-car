"""Recognize the painted yellow centerline in frames from the Gazebo camera."""
import cv2


def detect_centerline(frame):
    height, width = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (15, 75, 135), (42, 255, 255))
    mask[: int(height * 0.43)] = 0
    mask[:, int(width * 0.62):] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        _, _, span_x, span_y = cv2.boundingRect(contour)
        if span_y < height * 0.115 or span_x < width * 0.10:
            continue
        _, dimensions, _ = cv2.minAreaRect(contour)
        short, long = sorted(dimensions)
        if short > 0 and long / short >= 4:
            return contour
    return None
