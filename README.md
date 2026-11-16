# ECSE 373 Project Execution Plan: Autonomous Ball-Catching Robot in CoppeliaSim

## 1. Project Overview & Technical Architecture

This project integrates core **ECSE 373** concepts (**Robot Vision**, **Alpha-Beta Filtering**, and **Inverse Kinematics**) with two advanced extensions (**3D Stereo Ray Triangulation** and **Velocity-Aligned Catching**) to intercept randomly launched projectiles in real time.

### System Data Flow
```text
[Stereo Vision Sensors (Left & Right)]
       |
       v  (2D HSV Color Centroids: u_L, v_L, u_R, v_R)
[3D Stereo Ray Triangulation]
       |
       v  (Noisy 3D World Coordinates: x, y, z)
[Gravity-Compensated Alpha-Beta Filter]
       |
       v  (Smoothed State: x, y, z, vx, vy, vz)
[Ballistic Landing & Impact Solver]
       |
       v  (Target Catch Pose + Incoming Velocity Vector)
[UR5 Inverse Kinematics & Velocity-Aligned Catcher]
```

### Rubric Alignment Strategy (ECSE 373)
* **Integration of Topics (5/5):** Connects Robot Vision, Alpha-Beta state estimation, and 6-DOF Inverse Kinematics in a closed real-time loop.
* **Technical Complexity (5/5):** Extends course material with 3D stereo epipolar ray intersection and velocity-vector cup orientation alignment.
* **Quantitative Benchmarking (5/5):** Compares a **Nominal Baseline** (unfiltered/reactive tracking) against the **Full Predictive System** across 50 randomized throws using **Catch Success Rate (%)** and **Landing Prediction RMSE (cm)**.
* **Live Demo & Polish (15/15):** Features real-time trajectory plotting and live parameter variables (`alpha`, `beta`, launch speed, synthetic camera noise) to demonstrate capabilities and failure modes.

---

## 2. Team Roles & Responsibilities

Each team member owns one technical module, one quantitative experiment for the GitHub report, and a ~2.5-minute segment of the 10-minute presentation.

### Member 1: Simulation Environment, IK Rigging & Automated Testbench
* **Technical Implementation:**
  * Build the CoppeliaSim scene with a **UR5** manipulator, a custom funnel/cup end-effector, and two calibrated `Vision_sensor` objects (`Left` and `Right`).
  * Configure CoppeliaSim's `simIK` module (`IK_tip` attached to the cup opening, `IK_target` dummy in world space) and set simulation time step to `dt = 10 ms`.
  * Write the randomized ball launcher script in CoppeliaSim (resetting ball position and applying randomized launch velocities within reachable bounds).
* **Report & Demo Deliverables:**
  * Document the scene geometry, camera extrinsics, and workspace reachability limits in `README.md`.
  * Run the automated 50-throw testbench to record overall **Catch Success Rate (%)**.

### Member 2: Stereo Robot Vision & 3D Localization
* **Technical Implementation:**
  * Implement OpenCV HSV color thresholding and image moments to extract `(u, v)` centroids from both vision sensors.
  * Implement 3D ray-intersection triangulation using camera field-of-view (FoV) intrinsics and CoppeliaSim transformation matrices.
* **Report & Demo Deliverables:**
  * Generate a **3D Vision Localization Error plot** comparing stereo-triangulated `(x, y, z)` coordinates against CoppeliaSim ground-truth coordinates (`sim.getObjectPosition`).
  * Explain pinhole projection and stereo ray triangulation during the presentation.

### Member 3: Gravity-Compensated Alpha-Beta Filter & Landing Predictor
* **Technical Implementation:**
  * Implement the `BallAlphaBetaPredictor` class to filter noisy 3D vision points and estimate instantaneous velocity `(vx, vy, vz)`.
  * Solve projectile motion equations (`z(t) = z_catch`) to output the predicted landing coordinate `(x_catch, y_catch, z_catch)` and arrival time.
* **Report & Demo Deliverables:**
  * Build a **real-time Matplotlib plot** displaying raw noisy vision points vs. smoothed Alpha-Beta trajectory predictions during the live demo.
  * Lead the live parameter-tweaking demo by adjusting `alpha` and `beta` gains in real time.

### Member 4: Catching Strategy, Benchmarking & Failure Mode Analysis
* **Technical Implementation:**
  * Implement end-effector orientation alignment so the catcher cup tilts perpendicular to the incoming velocity vector `v_impact` at `t_catch`.
  * Add workspace safety bounds (preventing the robot from chasing out-of-reach throws) and build the **Nominal Baseline** controller (catching without Alpha-Beta velocity prediction) for benchmarking.
* **Report & Demo Deliverables:**
  * Compile the **Nominal vs. Tuned System Benchmark Table** in `README.md`.
  * Trigger and explain **failure modes** during the live demo (e.g., excessive launch velocities exceeding UR5 joint speed limits, or throws outside the reachable workspace).

---

## 3. Two-Week Project Timeline & Milestones

### Phase 1: Foundation & Parallel Module Development (Days 1-4)
* **Goal:** Every member builds and tests their component independently using simulated or ground-truth inputs.
* **Day 1:**
  * **All:** Initialize GitHub repository with folder structure (`/src`, `/scenes`, `/results`, `README.md`) and install dependencies (`coppeliasim-zmqremoteapi-client`, `numpy`, `opencv-python`, `matplotlib`).
  * **Member 1:** Place UR5, catcher cup, two cameras, and ball in CoppeliaSim; verify `simIK` moves the cup when dragging `IK_target`.
* **Day 2:**
  * **Member 1:** Finish randomized ball launcher script (`dt = 10 ms`) and share exact camera positions/FoV with Member 2.
  * **Member 2:** Write HSV thresholding script and verify 2D `(u, v)` detection on static camera frames.
* **Day 3:**
  * **Member 3:** Implement `BallAlphaBetaPredictor` and test it offline on synthetic noisy parabolic trajectories.
  * **Member 4:** Implement workspace radius checks and cup orientation math (`v_impact` alignment).
* **Day 4 (Checkpoint 1 - Integration Sync):**
  * **Member 2:** Complete 3D stereo ray triangulation and verify `< 2 cm` error against CoppeliaSim ground truth.
  * **Member 3 & 4:** Test predictor + IK catcher inside CoppeliaSim using ground-truth ball positions (`sim.getObjectPosition`) to verify physical catches work before adding camera noise.

### Phase 2: Full System Integration & Tuning (Days 5-8)
* **Goal:** Connect stereo vision to the Alpha-Beta predictor and IK controller in a single real-time loop.
* **Day 5:**
  * **All:** Connect Member 2's 3D stereo output into Member 3's Alpha-Beta filter and Member 4's IK target controller.
* **Day 6:**
  * **Member 3 & 4:** Tune `alpha` and `beta` gains to balance noise smoothing vs. prediction lag; tune cup tilt angles to prevent rim bounce-outs.
* **Day 7:**
  * **Member 1 & 4:** Build the **Nominal Baseline** mode (toggleable flag in code) and add workspace/velocity failure-mode triggers for the live demo.
* **Day 8 (Checkpoint 2 - Feature Freeze):**
  * **All:** Lock core code. Verify that running `python catch_controller.py` runs continuously across multiple consecutive random launches without crashing.

### Phase 3: Benchmarking, GitHub Report & Presentation Prep (Days 9-14)
* **Goal:** Gather quantitative rubric metrics, build the GitHub page, and rehearse the 10-minute presentation + 5-minute live demo.
* **Day 9:**
  * **Member 1 & 4:** Run 50 automated throws for the **Nominal Baseline** and 50 throws for the **Tuned Predictive System**; log catch rates and RMSE values.
* **Day 10:**
  * **Member 2 & 3:** Generate high-resolution plots (3D localization error, raw vs. filtered trajectory convergence) and record screen-capture GIFs/videos of successful catches and failure modes.
* **Day 11:**
  * **All:** Populate the GitHub `README.md` with all 6 required sections (`Title`, `Team Members and Roles`, `Introduction`, `Approach`, `Results`, `Conclusion`), embedded GIFs, and benchmark tables.
* **Day 12:**
  * **All:** Build the 10-minute slide deck (approx. 2-3 slides per member) focusing on technical breakdown, results, and robotics takeaways.
* **Day 13 (Checkpoint 3 - Dress Rehearsal):**
  * **All:** Practice the full 10-minute presentation + 5-minute live demo end-to-end, testing live parameter tweaks (`alpha`, `beta`, launch speed) to ensure nothing breaks on stage.
* **Day 14:**
  * **All:** Final repository cleanup, verify `requirements.txt` and setup instructions on a clean machine, and submit GitHub link to Canvas.

---

## 4. Core Python Implementation (`BallAlphaBetaPredictor`)

```python
import numpy as np

class BallAlphaBetaPredictor:
    """Gravity-compensated Alpha-Beta filter and ballistic landing predictor."""

    def __init__(self, alpha=0.65, beta=0.25, gravity=9.81, catch_z=0.5):
        self.alpha = alpha
        self.beta = beta
        self.g = gravity
        self.catch_z = catch_z
        self.pos = None  # [x, y, z]
        self.vel = None  # [vx, vy, vz]
        self.last_t = None

    def reset(self):
        self.pos = None
        self.vel = None
        self.last_t = None

    def update(self, t, measured_pos):
        measured_pos = np.array(measured_pos, dtype=float)

        if self.pos is None:
            self.pos = measured_pos
            self.vel = np.zeros(3)
            self.last_t = t
            return None

        dt = t - self.last_t
        if dt <= 1e-4:
            return None

        # 1. Predict state forward using projectile kinematics
        pred_pos = self.pos + self.vel * dt + np.array([0.0, 0.0, -0.5 * self.g * (dt ** 2)])
        pred_vel = self.vel + np.array([0.0, 0.0, -self.g * dt])

        # 2. Compute measurement residual
        residual = measured_pos - pred_pos

        # 3. Update state with Alpha-Beta gains
        self.pos = pred_pos + self.alpha * residual
        self.vel = pred_vel + (self.beta / dt) * residual
        self.last_t = t

        return self.predict_interception()

    def predict_interception(self):
        """Returns (target_xyz, impact_velocity_vector, time_to_catch) at z = catch_z."""
        z0, vz0 = self.pos[2], self.vel[2]

        discriminant = (vz0 ** 2) - 2.0 * self.g * (z0 - self.catch_z)
        if discriminant < 0:
            return None

        t_to_catch = (vz0 + np.sqrt(discriminant)) / self.g
        if t_to_catch <= 0:
            return None

        x_catch = self.pos[0] + self.vel[0] * t_to_catch
        y_catch = self.pos[1] + self.vel[1] * t_to_catch
        v_impact = np.array([self.vel[0], self.vel[1], vz0 - self.g * t_to_catch])

        return [float(x_catch), float(y_catch), float(self.catch_z)], v_impact, t_to_catch
```

---

## 5. Benchmark Table Template (For GitHub `README.md`)

| Performance Metric | Nominal Baseline (Unfiltered / Reactive) | Predictive System (Stereo Vision + Alpha-Beta + Cup Tilt) | Improvement |
| :--- | :---: | :---: | :---: |
| **Catch Success Rate (50 Throws)** | `XX%` | `XX%` | `+XX%` |
| **Landing Prediction RMSE** | `XX.X cm` | `X.X cm` | `-XX.X cm` |
| **3D Stereo Localization Error** | `X.X cm` | `X.X cm` | Baseline Sensor Accuracy |
| **Mean Reaction Lead Time** | `0.00 s` | `0.XX s` | `+0.XX s` |
