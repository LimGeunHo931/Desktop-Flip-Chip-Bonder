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

# Load calibration data
path = Path(__file__).resolve().parent

data = np.load(
    path / "vision_calibration_v2.npz"
)

H = data["homography"]
reference = data["reference"]
J = data["matrix"]

scale = np.array([
    0.001, 0.001, math.radians(1)
])

lower = np.array([-12.5, -12.5, -5.0])
upper = np.array([12.5, 12.5, 5.0])


def show_image(error, status):

    img = capture()

    corrected = cv2.warpPerspective(
        img, H, (640, 640)
    )

    cv2.drawMarker(
        corrected,
        (320, 320),
        (0, 0, 255),
        cv2.MARKER_CROSS, 30, 2
    )

    cv2.putText(
        corrected, status,
        (15, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7, (0, 255, 0), 2
    )

    cv2.putText(
        corrected,
        f"dU: {error[0]:.2f} px",
        (15, 60),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6, (0, 255, 255), 2
    )

    cv2.putText(
        corrected,
        f"dV: {error[1]:.2f} px",
        (15, 85),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6, (0, 255, 255), 2
    )

    cv2.putText(
        corrected,
        f"dAngle: {error[2]:.3f} deg",
        (15, 110),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6, (0, 255, 255), 2
    )

    cv2.imshow("Auto Alignment", corrected)


def auto_align():

    if abs(sim.getJointPosition(z_joint)) > 1e-6:
        raise RuntimeError("Return Z to HOME")

    for iteration in range(61):

        current = measure(H)

        error = difference(reference, current)

        print(
            f"Iteration {iteration}:",
            np.round(error, 3)
        )

        # Alignment tolerance
        if (
            abs(error[0]) <= 1.5
            and abs(error[1]) <= 1.5
            and abs(error[2]) <= 0.35
        ):
            show_image(
                error, "ALIGNMENT COMPLETE"
            )

            print("ALIGNMENT COMPLETE")
            return True

        show_image(error, "ALIGNING")

        if cv2.waitKey(300) & 0xFF == ord("q"):
            print("ALIGNMENT CANCELLED")
            return False

        if iteration == 60:
            break

        # Calculate motion from vision error
        correction = np.linalg.solve(J, error)

        # Feedback gain
        correction *= 0.2

        # Limit correction per iteration
        correction = np.clip(
            correction,
            [-0.5, -0.5, -0.2],
            [0.5, 0.5, 0.2]
        )

        position = np.array([
            sim.getJointPosition(j) for j in joints
        ]) / scale

        target = position + correction

        if np.any(target < lower) or np.any(target > upper):
            print("AXIS LIMIT REACHED")
            return False

        for j, p, s in zip(joints, target, scale):
            sim.setJointPosition(j, float(p * s))

        time.sleep(0.3)

    print("ALIGNMENT NOT CONVERGED")
    return False


# Check Z position
if abs(sim.getJointPosition(z_joint)) > 1e-6:
    raise RuntimeError("Return Z to HOME")

# Create intentional alignment error
sim.setJointPosition(joints[0], 0.003)
sim.setJointPosition(joints[1], -0.002)
sim.setJointPosition(joints[2], math.radians(2))

time.sleep(0.5)

print("INITIAL MISALIGNMENT CREATED")

initial_error = difference(
    reference, measure(H)
)

show_image(initial_error, "BEFORE ALIGNMENT")

cv2.waitKey(1500)

# Start automatic alignment
success = auto_align()

# Actual position for verification only
final_position = np.array([
    sim.getJointPosition(j) for j in joints
]) / scale

print("\nFinal axis positions:")
print("X:", final_position[0], "mm")
print("Y:", final_position[1], "mm")
print("Theta:", final_position[2], "deg")

print("Success:", success)

cv2.waitKey(0)
cv2.destroyAllWindows()


