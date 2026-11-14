# Robotics-Project
Final Project for ECSE373 with Krish, Hoang, and Reid
# CoppeliaSim Ball-Catching Robot Project Guide

This document outlines the system architecture, team role breakdown, starter Python code, and scene setup checklist for building a vision-guided ball-catching robot in CoppeliaSim.

---

## 1. Team Role Breakdown

Divide the project into **4 independent modules** so every team member has a clear, self-contained task that integrates cleanly at the end:

* **Person 1: Scene Builder & Launcher (CoppeliaSim Setup)**
  * **Job:** Build the scene with a **UR5** robot arm, attach a cup or funnel to the wrist, place two `Vision Sensors` overlooking the workspace, and write a small script that spawns and launches a bright green sphere toward the robot with random velocities.
* **Person 2: Stereo Vision Tracker (OpenCV)**
  * **Job:** Read images from the two cameras, locate the green ball's `(u, v)` pixel center in both views, and triangulate those two 2D points into one 3D `(x, y, z)` coordinate.
* **Person 3: Trajectory Predictor (NumPy / Physics)**
  * **Job:** Collect a sliding window of recent `(time, x, y, z)` points, fit a parabolic trajectory, and calculate the exact `(x, y, z)` coordinates where the ball will cross `z = 0.5m` (the catching height).
* **Person 4: Robot IK & Catching Controller**
  * **Job:** Take the predicted `(x, y, z)` target from Person 3 and command the UR5's Inverse Kinematics (IK) target dummy to reach that position before the ball arrives.

---

## 2. Starter Code: Complete Python Controller (`catch_controller.py`)

Use Python with CoppeliaSim's **ZeroMQ Remote API** so your team can collaborate using standard tools (OpenCV, NumPy, and Git).

### Prerequisites
Install the required Python libraries:
```bash
pip install coppeliasim-zmqremoteapi-client numpy opencv-python
```

### Controller Script (`catch_controller.py`)
```python
import time
import numpy as np
import cv2
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# 1. Connect to CoppeliaSim
client = RemoteAPIClient()
sim = client.require('sim')

# Get Object Handles (Make sure object names in CoppeliaSim match these!)
cam_left = sim.getObject('/Vision_sensor_left')
cam_right = sim.getObject('/Vision_sensor_right')
ik_target = sim.getObject('/IK_target')  # Dummy that the robot arm follows
ball_handle = sim.getObject('/Ball')     # Used ONLY for testing before vision is ready

# Camera parameters (Must match your Vision Sensor properties in CoppeliaSim)
RES = 256
FOV_DEG = 60.0
FOCAL_LENGTH = (RES / 2.0) / np.tan(np.deg2rad(FOV_DEG / 2.0))

# Catching plane height (meters above ground)
CATCH_Z = 0.5
GRAVITY = 9.81

# Sliding window for trajectory points: [(t, x, y, z), ...]
history = []


def detect_ball_2d(cam_handle):
    """[PERSON 2] Finds the (u, v) pixel center of a bright green ball."""
    img, res = sim.getVisionSensorImg(cam_handle)
    img = np.frombuffer(img, dtype=np.uint8).reshape((res, res, 3))
    img = cv2.flip(img, 0)  # CoppeliaSim images are upside-down

    # Convert RGB to HSV and threshold for bright green
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (40, 100, 100), (80, 255, 255))

    moments = cv2.moments(mask)
    if moments['m00'] > 50:  # Minimum pixel area to ignore noise
        u = moments['m10'] / moments['m00']
        v = moments['m01'] / moments['m00']
        return np.array([u, v])
    return None


def triangulate_3d(uv_left, uv_right):
    """[PERSON 2] Converts two 2D pixel points into a 3D world point."""
    def get_ray(cam_handle, uv):
        # Normalized camera ray (CoppeliaSim cameras look along +Z)
        x_cam = (uv - RES / 2.0) / FOCAL_LENGTH
        y_cam = (uv - RES / 2.0) / FOCAL_LENGTH
        ray_local = np.array([x_cam, y_cam, 1.0])
        ray_local /= np.linalg.norm(ray_local)

        # Transform ray to world coordinates
        mat = np.array(sim.getObjectMatrix(cam_handle, -1)).reshape(3, 4)
        origin = mat[:, 3]
        ray_world = mat[:, :3] @ ray_local
        return origin, ray_world

    p1, d1 = get_ray(cam_left, uv_left)
    p2, d2 = get_ray(cam_right, uv_right)

    # Closest point of approach between two 3D skew lines
    n = np.cross(d1, d2)
    n2 = np.cross(d2, n)
    c1 = p1 + (np.dot((p2 - p1), n2) / np.dot(d1, n2)) * d1
    return c1


def predict_landing(points):
    """[PERSON 3] Fits trajectory to (t, x, y, z) history and solves for CATCH_Z."""
    data = np.array(points)
    t = data[:, 0] - data  # Normalize time relative to first detection
    x, y, z = data[:, 1], data[:, 2], data[:, 3]

    # Fit linear motion for X and Y: p(t) = v*t + p0
    vx, x0 = np.polyfit(t, x, 1)
    vy, y0 = np.polyfit(t, y, 1)

    # Fit vertical motion accounting for gravity: z(t) + 0.5*g*t^2 = vz0*t + z0
    z_compensated = z + 0.5 * GRAVITY * (t ** 2)
    vz0, z0 = np.polyfit(t, z_compensated, 1)

    # Solve -0.5*g*t^2 + vz0*t + (z0 - CATCH_Z) = 0
    coeffs = [-0.5 * GRAVITY, vz0, z0 - CATCH_Z]
    roots = np.roots(coeffs)
    real_roots = [r.real for r in roots if np.isreal(r) and r.real > t[-1]]

    if not real_roots:
        return None

    t_catch = max(real_roots)  # Pick the downward-arc intersection
    x_catch = x0 + vx * t_catch
    y_catch = y0 + vy * t_catch
    return [float(x_catch), float(y_catch), float(CATCH_Z)]


# --- Main Simulation Loop ---
sim.startSimulation()
print("Simulation started. Waiting for ball...")

try:
    while sim.getSimulationState() != sim.simulation_stopped:
        t_now = sim.getSimulationTime()

        # STEP 1: Get 3D ball position
        uv_l = detect_ball_2d(cam_left)
        uv_r = detect_ball_2d(cam_right)

        if uv_l is not None and uv_r is not None:
            pos_3d = triangulate_3d(uv_l, uv_r)
            
            # Reset history if a new throw starts (ball jumped back to launcher)
            if history and np.linalg.norm(pos_3d - history[-1][1:]) > 1.0:
                history.clear()

            history.append([t_now, pos_3d, pos_3d, pos_3d])
            if len(history) > 15:
                history.pop(0)

            # STEP 2: Predict & Move Robot once we have enough frames
            if len(history) >= 6:
                target_pos = predict_landing(history)
                if target_pos is not None:
                    # Check if target is within robot reach (e.g., 0.85m radius for UR5)
                    if np.linalg.norm(target_pos[:2]) < 0.85:
                        # [PERSON 4] Move IK target dummy
                        sim.setObjectPosition(ik_target, -1, target_pos)

        time.sleep(0.01)
finally:
    sim.stopSimulation()
```

---

## 3. Essential Scene Setup Checklist

Follow these steps in CoppeliaSim so the Python script runs without errors:

* **Simulation Time Step:** Go to *Simulation Settings* and set `dt = 10 ms` (`0.01s`). At the default `50 ms`, fast balls move too far per frame and clip through the catcher.
* **Vision Sensors:** Add two perspective `Vision Sensors` named `Vision_sensor_left` and `Vision_sensor_right` with resolution `256x256` and a `60°` Field of View overlapping the flight zone.
* **Ball Setup:** Create a dynamic sphere named `Ball` (radius `0.03m`) colored bright green (`RGB: 0, 255, 0`).
* **Robot IK Setup:**
  1. Drag a **UR5** robot into the scene (`Robots -> non-mobile -> UR5`).
  2. Attach a hollow cup or funnel shape to the UR5's tip (`UR5_connection`), ensuring its physics properties are set to **Respondable** and **Static/Non-dynamic** (parented to the wrist).
  3. Create two Dummies: place `IK_tip` at the center of the cup opening (parented to the cup) and `IK_target` in the world root.
  4. Use **Modules -> Kinematics -> Inverse Kinematics Generator** (or `simIK` in a Lua child script on the UR5) to link the `UR5` base, `IK_tip`, and `IK_target`.
* **Parallel Testing Shortcut:** Before Person 2 finishes the stereo vision tracking, Person 3 and Person 4 can test their trajectory prediction and robot motion immediately by replacing the vision calls with:
  ```python
  pos_3d = sim.getObjectPosition(ball_handle, -1)
  ```
