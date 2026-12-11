"""Detect the red octagonal board used on the Gazebo test track."""
import cv2


def stop_candidates(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 100, 80), (12, 255, 255))
    mask |= cv2.inRange(hsv, (168, 100, 80), (179, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(contour) < 120:
            break
        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, 0.026 * perimeter, True)
        x, y, width, height = cv2.boundingRect(polygon)
        if (6 <= len(polygon) <= 9 and cv2.isContourConvex(polygon)
                and 0.72 <= width / height <= 1.28
                and 0.70 <= cv2.contourArea(contour) / (width * height) <= 0.92):
            yield x, y, width, height
