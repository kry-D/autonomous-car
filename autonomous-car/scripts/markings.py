"""Classify a yellow centre marking from its visible runs in the camera ROI."""
import numpy as np


def classify_marking(frame):
    h, w = frame.shape[:2]
    top = int(0.43 * h)
    roi = frame[top:, :int(0.62 * w)].astype(np.int16)
    blue, green, red = roi.transpose(2, 0, 1)
    mask = (red > 100) & (green > 85) & (red >= green - 10) & (red - blue > 50) & (green - blue > 35)
    runs = []
    current = []
    for row in np.flatnonzero(mask.any(axis=1)):
        xs = np.flatnonzero(mask[row])
        # Omit broad yellow surfaces and ambiguous rows with multiple objects.
        if xs[-1] - xs[0] > 0.10 * w:
            continue
        if current and row - current[-1][0] > 3:
            runs.append(current)
            current = []
        current.append((row, (xs[0] + xs[-1]) / 2))
    if current:
        runs.append(current)
    runs = [np.asarray(run) for run in runs if len(run) >= max(4, h // 100)]
    if not runs:
        return "unknown"
    # Perspective on the known right lane: near pixels fall left of far pixels.
    candidates = [run for run in runs if run[0, 1] - run[-1, 1] >= 2]
    if len(candidates) >= 2:
        for first, last in zip(candidates, candidates[1:]):
            gap = last[0, 0] - first[-1, 0]
            if gap < 0.012 * h or gap > 0.25 * h:
                continue
            xy = np.vstack((first, last))
            slope, offset = np.polyfit(xy[:, 0], xy[:, 1], 1)
            error = np.max(np.abs(xy[:, 1] - (slope * xy[:, 0] + offset)))
            if -6 < slope < -0.15 and error < 0.023 * w:
                return "dashed"
        return "unknown"
    if len(candidates) == 1:
        stripe = candidates[0]
        if stripe[-1, 0] - stripe[0, 0] >= 0.16 * h and stripe[0, 1] - stripe[-1, 1] >= 0.12 * w:
            return "solid"
    return "unknown"
