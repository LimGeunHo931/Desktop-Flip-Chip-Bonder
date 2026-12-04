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


def detect():
    sim.handleVisionSensor(sensor)
    img, res = sim.getVisionSensorImg(sensor)

    img = np.frombuffer(img, dtype=np.uint8)
    img = img.reshape(res[1], res[0], 3)
    img = cv2.flip(img, 0)
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array([35, 70, 40]),
        np.array([85, 255, 255])
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        raise RuntimeError("Substrate not detected")

    c = max(contours, key=cv2.contourArea)
    M = cv2.moments(c)

    if M["m00"] < 500:
        raise RuntimeError("Invalid substrate area")

    cx = M["m10"] / M["m00"]
    cy = M["m01"] / M["m00"]

    angle = 0.5 * math.degrees(math.atan2(
        2 * M["mu11"],
        M["mu20"] - M["mu02"]
    ))

    return np.array([cx, cy, angle])


def measure():
    samples = [detect() for _ in range(5)]

    angles = np.array([s[2] for s in samples])
    angles = np.radians(angles * 2)

    angle = math.degrees(math.atan2(
        np.mean(np.sin(angles)),
        np.mean(np.cos(angles))
    )) / 2

    result = np.mean(samples, axis=0)
    result[2] = angle

    return result


def difference(a, b):
    d = a - b
    d[2] = (d[2] + 90) % 180 - 90
    return d


def calibrate():
    initial = np.array([
        sim.getJointPosition(j) for j in joints
    ])

    if abs(sim.getJointPosition(z_joint)) > 0.000001:
        raise RuntimeError("Return Z to HOME first")

    if np.max(np.abs(initial)) > 0.000001:
        raise RuntimeError("Return all axes to HOME first")

    reference = measure()

    print("Reference:", reference)

    J = np.zeros((3, 3))

    steps = [0.001, 0.001, math.radians(1)]
    names = ["X", "Y", "Theta"]

    try:
        for i in range(3):

            sim.setJointPosition(
                joints[i], initial[i] + steps[i]
            )
            time.sleep(0.3)
            plus = measure()

            sim.setJointPosition(
                joints[i], initial[i] - steps[i]
            )
            time.sleep(0.3)
            minus = measure()

            J[:, i] = difference(plus, minus) / 2

            sim.setJointPosition(
                joints[i], initial[i]
            )

            print(names[i], ":", J[:, i])

    finally:
        for j, p in zip(joints, initial):
            sim.setJointPosition(j, float(p))

    print("\nCalibration Matrix:")
    print(J)

    if np.linalg.matrix_rank(J) < 3:
        raise RuntimeError("Calibration matrix is singular")

    path = Path(__file__).resolve().parent

    np.savez(
        path / "vision_calibration.npz",
        reference=reference,
        matrix=J
    )

    print("\nCALIBRATION COMPLETE")


calibrate()
