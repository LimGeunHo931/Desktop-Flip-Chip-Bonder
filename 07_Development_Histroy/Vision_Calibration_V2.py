from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import cv2
import numpy as np
import math
import time
from pathlib import Path

client = RemoteAPIClient()
sim = client.require("sim")

sensor = sim.getObject("/Bonding_Vision")

joints = [
    sim.getObject("/X_joint"),
    sim.getObject("/Y_joint"),
    sim.getObject("/Theta_joint")
]

z_joint = sim.getObject("/Z_joint")


def capture():
    sim.handleVisionSensor(sensor)
    img, res = sim.getVisionSensorImg(sensor)

    img = np.frombuffer(img, dtype=np.uint8)
    img = img.reshape(res[1], res[0], 3)
    img = cv2.flip(img, 0)

    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)


def get_corners(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array([35, 70, 40]),
        np.array([85, 255, 255])
    )

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        raise RuntimeError("Substrate not detected")

    c = max(contours, key=cv2.contourArea)

    if cv2.contourArea(c) < 500:
        raise RuntimeError("Substrate area too small")

    hull = cv2.convexHull(c)
    perimeter = cv2.arcLength(hull, True)

    for eps in [0.01, 0.015, 0.02, 0.03, 0.04]:
        approx = cv2.approxPolyDP(
            hull, eps * perimeter, True
        )
        if len(approx) == 4:
            break

    if len(approx) != 4:
        raise RuntimeError("Four corners not detected")

    pts = approx.reshape(4, 2)
    pts = pts[np.argsort(pts[:, 0])]

    left = pts[:2]
    right = pts[2:]

    left = left[np.argsort(left[:, 1])]
    right = right[np.argsort(right[:, 1])]

    return np.float32([
        left[0], right[0],
        right[1], left[1]
    ])


def measure(H):
    img = capture()
    corners = get_corners(img)

    p = cv2.perspectiveTransform(
        corners.reshape(1, 4, 2), H
    )[0]

    center = np.mean(p, axis=0)

    edge = (p[1] - p[0]) + (p[2] - p[3])

    angle = math.degrees(
        math.atan2(edge[1], edge[0])
    )

    return np.array([
        center[0], center[1], angle
    ])


def difference(a, b):
    d = a - b
    d[2] = (d[2] + 180) % 360 - 180
    return d


if abs(sim.getJointPosition(z_joint)) > 1e-6:
    raise RuntimeError("Return Z to HOME")

initial = [
    sim.getJointPosition(j) for j in joints
]

if max(abs(p) for p in initial) > 1e-6:
    raise RuntimeError("Return all axes to HOME")

# Perspective calibration
img = capture()
src = get_corners(img)

dst = np.float32([
    [220, 220],
    [420, 220],
    [420, 420],
    [220, 420]
])

H = cv2.getPerspectiveTransform(src, dst)

reference = measure(H)

J = np.zeros((3, 3))

steps = [0.001, 0.001, math.radians(1)]
names = ["X", "Y", "Theta"]

try:
    for i in range(3):

        sim.setJointPosition(
            joints[i], initial[i] + steps[i]
        )
        time.sleep(0.3)
        plus = measure(H)

        sim.setJointPosition(
            joints[i], initial[i] - steps[i]
        )
        time.sleep(0.3)
        minus = measure(H)

        J[:, i] = difference(plus, minus) / 2

        sim.setJointPosition(
            joints[i], initial[i]
        )

        print(names[i], ":", J[:, i])

finally:
    for j, p in zip(joints, initial):
        sim.setJointPosition(j, p)

print("\nReference:", reference)
print("\nCalibration Matrix:")
print(J)

condition = np.linalg.cond(J)
print("\nCondition Number:", condition)

if not np.isfinite(condition) or condition > 1000:
    raise RuntimeError("Unstable calibration matrix")

path = Path(__file__).resolve().parent

np.savez(
    path / "vision_calibration_v2.npz",
    homography=H,
    reference=reference,
    matrix=J
)

print("\nCALIBRATION COMPLETE")

# Display corrected image
while True:

    img = capture()
    corrected = cv2.warpPerspective(
        img, H, (640, 640)
    )

    cv2.drawMarker(
        corrected, (320, 320),
        (0, 0, 255),
        cv2.MARKER_CROSS, 30, 2
    )

    cv2.imshow("Original Vision", img)
    cv2.imshow("Corrected Vision", corrected)

    if cv2.waitKey(100) & 0xFF == ord("q"):
        break

cv2.destroyAllWindows()
