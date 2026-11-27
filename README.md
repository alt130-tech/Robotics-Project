# ECSE 373 Final Project Fall 2026: Catch That Ball

## Team Members and Roles

**Reid:**
- Responsible for working through camera-vision and mid flight ball positioning to feed predictive path planning and inform the inverse kinematics of the basket
  - Camera-vision includes establishing camera locations and getting proper view of ball, calculating the centroid of the ball, using (kinematics?RAP209) to find position at .5 m off the ground
- Responsible for collaborating with Alex to use her ball launching code and establised scene to adapt his camera vision and tracking code so that they work together in Lua and Python
- Responsible for collaborating with Krish to ensure that his tracking/predictive code can actually feed Krish's part useable information

**Hoang:**
- Responsible for creating the basket in solidWorks for the balls to land in
- Responsible for connecting the basket to the end effector so as to not interfere with the robot's motion
- Responsible for placing a camera in the basket/above the basket (for what? HMN39)
- Responsible for collaborating with Alex to establish when the ball collides with the basket and will be considered caught

**Krish:**
- Responsible for orienting the end effector so that the basket is always up-right so the ball can be caught if thrown within the vicinty of the basket
- Responsible for working through the inverse kinematics required to position the robot where it needs to be according to predictive path planning (does this sound right? KSG84)
- Responible for collaborating with Reid to take the information that Reid gathers about the position of the ball to move the basket to where the ball will land

**Alex:**
- Responsible for writing the ball launching code and adding noise so that the ball acts as if there is a wind acting against it
- Responsible for collaborating with Reid to incorporate his camera vision and tracking code with her scene so that they work together in Lua and Python
- Responsible for collaborating with Hoang to establish when the ball collides with the basket and will be considered caught so that she can keep the ball regenerating
- Responsible for documentation and writing/organizing the final written report and presentation

## Introduction
### Motivation
This project was chosen for it's integration of multiple topics from our class. For a robotic system to catch a randomly moving object there are a lot of things that must happen in order for this complex task to succeed. The system must be able to first percieve the ball, then it must be able to predict its motion from noisy measurments, and then move to the right location before the ball gets there - all of this must happen in under a couple seconds. An error in any of these areas could cause the robot to miss catching the ball.

Using an integration of concepts that we learned in ECSE 373we will successfully complete this task.
| Course Concept | How We Use It | Where We Use It | 
|---|---|---|
| **Computer vision and camera models** | RGB color detection and differentiation, pixel centroid detection, and the pinhole matrix built from each camera's field of view and resolution | [Computer Vision](computer_vision.py) |
| **Coordinate frames and homogeneous transforms** | Rotating camera rays into the world frame; expressing target poses in the robot base frame; building a rotation matrix for the basket orientation | - [Inverse Kinematic Solver](IK_solver.ttt)  - [Computer Vision](computer_vision.py) |
| **Inverse kinematics** | Solving for a 7-joint configuration that reaches a full 6-DOF target pose using `simIK` | [Inverse Kinematic Solver](IK_solver.ttt) |
| **Trajectory generation** | Velocity-, acceleration- and jerk-limited joint motion using `sim.moveToConfig` | [Inverse Kinematic Solver](IK_solver.ttt) |

However, we also go beyond the scope of what we learned to integrate in ECSE 373 by utilizing proportioncal control. After the arm reaches the predicted catch point, a proportional controller keeps nudging the basket toward the latest ball estimate. This corrects prediction errors and sensor noise so the ball lands in the center of the basket. We also are utilizing stereo triangulation by using two overlapping camera rays to track the ball's constantly changing depth.

Our final demo is a real-time CoppeliaSim simulation in which:
 
1. A ball is launched toward a Franka Emika Panda arm with a randomized velocity.
2. Two cameras track the ball, and a live window shows both camera feeds with the detected ball marked.
3. The system predicts where the ball will cross the catch height and sends that point to the robot.
4. The arm moves its basket to the catch point, aims the opening at the incoming ball, and catches it.

The launch parameters can be changed live to show both the system's capabilities and its failure modes. The range of the ball's launch can be changed as well as the amount of noise the ball incurs as it travels.

---

## Approach

With the task laid out before us, we split this into two separate sections:
1. Launching and Tracking the Ball
2. Catching and Repeating the Motion

Within each of these sections there were many different files and steps necessary to ensure that they would work not only individually, but as kne homogenous project.

### Part 1: Launch and Track

#### Launching the Ball
- [Original Ball Launching Script](Ball_Launch_Code)

What it does and how it does it (alt130)

#### Tracking the Ball
- [Original Computer Vision Ball Tracking](computer_vision.py)

What it does and how it does it -- RAP209 (don't fill in or edit yet please, I will do more just getting organization down first)

### Part 2: Catching the Ball and Repeating

#### Designing and Attaching the Basket
- ADD SOLIDWORKS FILE HERE

talk about how you designed it and why you designed it that way here (HMN39)

talk about how you went about attaching the basket to the end effector here (HMN39)

##### Limitations
include where you may have struggled and SPECIFIC DIMENSIONAL limitations. Justification for why we went with the size basket we went with (HMN39)

#### Orientation Angle 
- Is there a script for this? (KSG84 once you comment your code or like label anything ever I can write this)

Why this was necessary here

How we chose to tackle this problem here

##### Limitatoins
Here, does this get stuck in singularity? Give us less reach on the robot? Or are there no limitations truly with this configuration and we're golden.

#### Inverse Kinematics
- [Inverse Kinematics Solver](IK_solver.ttt)





To earn **5/5 on Integration of Topics & Technical Complexity**, this architecture connects three core **ECSE 373** concepts with two external robotics upgrades (stereo ray-intersection and velocity-aligned catching on a 7-DOF redundant manipulator):

```text
[CoppeliaSim Scene: 2x Vision Sensors + Franka Panda]
          |
          v  (Raw RGB Frames via ZeroMQ API)
[1. Robot Vision: HSV Segmentation + Stereo 3D Ray Triangulation]
          |
          v  (Noisy 3D World Coordinates: x, y, z)
[2. State Estimation: Gravity-Compensated Alpha-Beta Filter]
          |
          v  (Filtered Position, Velocity, Landing Spot & Arrival Time)
[3. Motion Control: 7-DOF Damped Least Squares IK + Cup Tilt Alignment]
          |
          v  (Target Pose Commands)
[Franka Emika Panda Catches Ball + Live Python Trajectory Plot]
```

### Why This Hits Every Rubric Dimension
* **Integration of Topics (5/5):** Combines **Robot Vision**, **Alpha-Beta Filtering**, and **Inverse Kinematics** in a closed real-time loop.
* **Technical Complexity (5/5):** Goes beyond standard lecture material by implementing **3D stereo epipolar ray-intersection**, **incoming-velocity cup orientation alignment**, and **7-DOF redundancy resolution via Damped Least Squares (DLS)**.
* **Quantitative Metrics (5/5):** Benchmarks a **Nominal Baseline** (no velocity filtering / reactive tracking) against the **Full Predictive System** across multiple quantitative metrics over 50 randomized launches.

---

## 2. Team Roles & Responsibilities (4-Person Split)

Every member owns a standalone module, a specific section of the GitHub `README.md`, and a ~2.5-minute speaking slot during the 10-minute presentation.

### Member 1: Simulation Environment, Franka IK Rigging & Launcher
* **Technical Implementation:**
  * Build the CoppeliaSim scene (`franka_catcher.ttt`) with a **7-DOF Franka Emika Panda** arm, custom catcher basket attached to `Franka_connection` (with `FrankaGripper` removed or bypassed), and two fixed perspective `Vision Sensors`.
  * Configure CoppeliaSim's `simIK` module using the **Damped Least Squares (DLS)** solver to handle the Franka's 7-DOF kinematic redundancy, and tune `Franka_joint1` through `Franka_joint7` velocity/acceleration limits for rapid interception.
  * Write the randomized ball launcher script (spawning spheres with randomized initial velocity vectors aimed toward the Franka workspace).
* **Report & Demo Deliverables:**
  * Document physical setup, Franka 7-DOF workspace envelope (`0.855 m` max reach), and system block diagram in `README.md`.
  * Run the automated 50-throw test batch to record **Catch Success Rate (%)**.

### Member 2: Stereo Robot Vision & 3D Localization
* **Technical Implementation:**
  * Implement OpenCV HSV color thresholding to extract the ball's 2D pixel centroids `(u_L, v_L)` and `(u_R, v_R)` from both cameras.
  * Implement pinhole camera ray projection and 3D skew-line closest-point triangulation using each camera's `sim.getObjectMatrix` transformation.
* **Report & Demo Deliverables:**
  * Generate a plot comparing **Vision-Estimated 3D Position vs. CoppeliaSim Ground Truth** and compute **3D Localization RMSE (cm)**.
  * Present the computer vision pipeline and camera calibration geometry during the presentation.

### Member 3: Alpha-Beta Filter & Trajectory Predictor
* **Technical Implementation:**
  * Implement the `BallAlphaBetaPredictor` class in Python (gravity-compensated Alpha-Beta state estimator).
  * Solve the ballistic quadratic intersection equation at `z = CATCH_Z` to output predicted landing coordinates `(x_catch, y_catch, z_catch)`, impact velocity vector `v_impact`, and time-to-impact `t_to_catch`.
* **Report & Demo Deliverables:**
  * Build a **real-time Matplotlib plot** displaying raw noisy vision points vs. smoothed Alpha-Beta predictions converging onto the landing spot.
  * Lead the **live parameter tweaking** portion of the 5-minute demo by adjusting `alpha` and `beta` gains in real time.

### Member 4: Catching Strategy, Benchmarking & Failure Mode Analysis
* **Technical Implementation:**
  * Implement end-effector orientation alignment (tilting the catcher basket normal into `-v_impact` so the ball enters cleanly without rim bounce) and workspace radius safety checks (`r < 0.75 m` from Franka base).
  * Build the **Nominal Baseline** mode (disabling predictive filtering / tracking raw position) for side-by-side comparison.
* **Report & Demo Deliverables:**
  * Compile the **Benchmark Comparison Table** (`Nominal` vs. `Predictive System`) for the GitHub `README.md`.
  * Demonstrate and explain **system failure modes** live (e.g., high-velocity throws exceeding Franka joint speed limits or launches outside the `0.75 m` safe catching envelope).

---

## 3. Two-Week Project Timeline & Integration Checkpoints

| Days | Milestone | Deliverables & Verification |
| :--- | :--- | :--- |
| **Days 1-3** | **Scene & Skeleton Setup** | **Member 1** finishes CoppeliaSim scene (`dt = 10ms`), Franka Panda + catcher basket, DLS `simIK` dummy setup, and ball launcher. **All members** verify Python ZeroMQ connection on their laptops. |
| **Days 4-6** | **Parallel Module Build** | **Member 2** tests 3D stereo triangulation accuracy against ground truth. **Member 3** tests `BallAlphaBetaPredictor` on simulated parabolic data. **Member 4** tests Franka cup orientation math. |
| **Day 7** | **Integration Checkpoint 1** | Merge Stereo Vision (Member 2) + Alpha-Beta Predictor (Member 3). Verify predicted `(x, y, z)` landing spot converges within `< 3 cm` before the ball hits the floor. |
| **Days 8-9** | **Full Closed-Loop Catching** | Connect Predictor output to Franka `IK_target` dummy (Member 1 & 4). Tune joint velocity limits (`150-180 deg/s`), DLS damping factor, and cup tilt angle. |
| **Day 10** | **Integration Checkpoint 2** | Full end-to-end automated catching working reliably on randomized throws. Record screen-capture videos/GIFs for the GitHub page. |
| **Days 11-12** | **Data Collection & Plots** | Run 50 throws on **Nominal Baseline** and 50 throws on **Full Predictive System**. Generate localization error plots, trajectory convergence plots, and benchmark table. |
| **Days 13-14** | **GitHub Page & Demo Prep** | Complete all 6 required `README.md` sections, verify clean repo installation instructions, build 10-minute slide deck, and rehearse live parameter tweaks + failure demos. |

---

## 4. Core Algorithm: Gravity-Compensated Alpha-Beta Predictor

Drop this class into `predictor.py` (owned by **Member 3**). It filters camera quantization noise and outputs both the predicted landing coordinates and the incoming velocity vector needed to orient the Franka's wrist:

```python
import numpy as np

class BallAlphaBetaPredictor:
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

        # Initialize state on first frame of a new throw
        if self.pos is None:
            self.pos = measured_pos
            self.vel = np.zeros(3)
            self.last_t = t
            return None

        dt = t - self.last_t
        if dt <= 1e-4:
            return None

        # 1. PREDICT step (kinematic model with gravity along -Z)
        pred_pos = self.pos + self.vel * dt + np.array([0.0, 0.0, -0.5 * self.g * (dt ** 2)])
        pred_vel = self.vel + np.array([0.0, 0.0, -self.g * dt])

        # 2. RESIDUAL (measurement innovation)
        residual = measured_pos - pred_pos

        # 3. UPDATE step (Alpha-Beta gain correction)
        self.pos = pred_pos + self.alpha * residual
        self.vel = pred_vel + (self.beta / dt) * residual
        self.last_t = t

        return self.predict_interception()

    def predict_interception(self):
        """Solves for where and when the ball crosses self.catch_z on its downward arc."""
        z0, vz0 = self.pos[2], self.vel[2]

        # Solve: -0.5*g*t^2 + vz0*t + (z0 - catch_z) = 0
        discriminant = (vz0 ** 2) - 2.0 * self.g * (z0 - self.catch_z)
        if discriminant < 0:
            return None

        # Pick downward-trajectory root
        t_to_catch = (vz0 + np.sqrt(discriminant)) / self.g
        if t_to_catch <= 0:
            return None

        x_catch = self.pos[0] + self.vel[0] * t_to_catch
        y_catch = self.pos[1] + self.vel[1] * t_to_catch

        # Incoming velocity vector at impact (used to tilt the Franka catcher cup)
        v_impact = np.array([self.vel[0], self.vel[1], vz0 - self.g * t_to_catch])

        return [float(x_catch), float(y_catch), float(self.catch_z)], v_impact, t_to_catch
```

---

## 5. Franka Emika Panda Scene Checklist (For Member 1)

* **Model Selection:** Load `Robots -> non-mobile -> FrankaEmikaPanda` from the CoppeliaSim Model Browser.
* **End-Effector & Basket:** Remove `FrankaGripper` (or mount directly to `Franka_connection`) and attach a lightweight hollow basket/cup shape. Set the basket to **Respondable** and **Static/Non-dynamic** (parented to `Franka_connection`).
* **7-DOF IK Configuration:** Place `IK_tip` at the open center of the basket and `IK_target` in the world root. Set the `simIK` solver method to **Damped Least Squares (DLS)** with a damping factor around `0.05-0.1` to resolve the 7th redundant joint smoothly.
* **Joint Speed Limits:** Increase `Franka_joint1` through `Franka_joint7` upper velocity limits to `150-180 deg/s` so the arm reaches targets well before `t_to_catch` expires.
* **Workspace Guardrail:** Reject any predicted `(x_catch, y_catch)` further than `0.75 m` radially from the Franka base (within its `0.855 m` physical reach limit) to prevent joint-limit lockup.

---

## 6. Quantitative Benchmark Template (For GitHub `README.md`)

To achieve **5/5 on "Measures performance quantifiably,"** populate this table in your repository's `Results` section using 50 automated throws per configuration:

| Performance Metric | Nominal Baseline (Raw Vision / No Filter) | Full Predictive System (Stereo + Alpha-Beta + 7-DOF Tilted Catch) |
| :--- | :---: | :---: |
| **Catch Success Rate (%)** | *TBD (e.g., 34%)* | *TBD (e.g., 88%)* |
| **Landing Prediction RMSE (cm)** | *TBD (e.g., 15.1 cm)* | *TBD (e.g., 2.4 cm)* |
| **3D Stereo Localization Error (cm)** | *TBD (e.g., 1.8 cm)* | *TBD (e.g., 1.8 cm)* |
| **Mean Interception Margin Time (ms)** | *TBD (e.g., 45 ms)* | *TBD (e.g., 210 ms)* |

---

## 7. GitHub `README.md` & Live Demo Checklist

* **Required `README.md` Structure:**
  1. `# Project Title`
  2. `## Team Members and Roles`
  3. `## Introduction` (Motivation, ECSE 373 concepts + 7-DOF Franka rationale, final deliverable)
  4. `## Approach` (System flow chart, Stereo Vision, Alpha-Beta Filter, 7-DOF DLS IK, experimental metrics)
  5. `## Results` (Embedded GIFs/YouTube demo video, error plots, benchmark table, qualitative analysis)
  6. `## Conclusion` (Summary, limitations, future improvements like spin/drag modeling)
* **5-Minute Live Demo Talking Points:**
  * **Live Parameter Tweaks:** Change `alpha` and `beta` live to demonstrate noise smoothing vs. filter lag, and adjust ball launch velocity.
  * **Real-Time Plot:** Display the live Matplotlib trajectory prediction plot side-by-side with CoppeliaSim.
  * **Failure Modes:** Demonstrate throws beyond the Franka's `0.75 m` safe reach envelope and ultra-fast throws that exceed joint velocity limits.
