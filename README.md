# ECSE 373 Final Project Fall 2026: Catch That Ball

## Team Members and Roles

**Reid:**
- Responsible for working through camera-vision and mid flight ball positioning to feed predictive path planning and inform the inverse kinematics of the basket
  - Camera-vision includes establishing camera locations and getting proper view of ball, calculating the centroid of the ball, using kinematics and estimation to find position at .5 m off the ground
- Responsible for collaborating with Alex to use her ball launching code and establised scene to adapt his camera vision and tracking code so that they work together in Lua and Python
- Responsible for collaborating with Krish to ensure that his tracking/predictive code can actually feed Krish's part useable information

**Hoang:**
- Responsible for 3D-modeling the basket in OnShape for the flying ball to be caught and land in
- Responsible for connecting the basket to the end effector of Franka robot and configure to basket to follow the robot's orientations, and making the robot not interfering with the robot's motion
- Responsible for placing a camera in the basket in order to track the ball position relative to the basket, potentially configure the robot position to match up with the ball **(CHECK IF TRUE AGAIN - HMN39)**
- Responsible for collaborating with Alex to establish when the ball collides with the basket and will be considered caught inside

**Krish:**
- Responsible for orienting the end effector so that the basket is always up-right so the ball can be caught if thrown within the vicinty of the basket
- Responsible for working through the inverse kinematics required to position the robot where it needs to be according to predictive path planning 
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

```mermaid
flowchart TB
    subgraph PART1 [Part 1: Launch and Track]
        direction LR
        L[Ball Launch Script<br/>Lua] -->|initial velocity vx, vy, vz| P[CoppeliaSim Simulator]
        P -->|ball in flight| CAM[Vision Sensors XY and XZ]
        CAM -->|RGB images in Python| SEG[RGB differentiation and Centroid<br/>my_functions.py]
        SEG -->|pixel centroid u, v per camera| RAY[Back-projection<br/>K inverse and camera rotation R]
        RAY -->|two world-frame rays: origin + direction| TRI[Stereo Triangulation<br/>position_best_guess]
        TRI -->|3D ball position + timestamp| PRED[Ballistic Fit and Catch-Point Prediction<br/>trajectory_calc, guess_catchPosition]
    end
```

#### Launching the Ball
- [Original Ball Launching Script](Ball_Launch_Code)

The goal of this portion was to establish a ball that will launch repeatedly and semi-randomly so that the Franka will have to move to the where the ball will end up in order to catch the ball. 

*Initialization*

  Within the simulation scene, there is a fully red (0,0,255) ball placed at the edge of the scene aligned with the robot when 'facing' the x direction. 

*Semi-Randomization*

  The ball must be launched semi-randomly so that it's orginial trajectory still lies within the range of the Franka's rated reach limits. The velocity is calculated by working backwards from a random start and finish point for the ball and a set flight duration. This is caluculated by:

  $$
  v_0 = \frac{(p_x - p_0)}{t} - \frac{1}{2}gt
  $$

- Catch Point Limitations: Reading the rated limits of the Franka establishes a maximum reach of about 855 mm so every $$p_x$$ value must be a fraction of this value and therefore capped at 855 mm. And then after experimentation it was observed that at a very small catch radii the Franka exprienced singularities and joint limits, as well as the occasional self-collision. In order to combat these issues we established a minimum catch radius of a little less than half the maximum reach of the arm (380 mm). These issues can also occur too far from the base of the arm, so in order to combat this a maximum radius was also established at about 80% of the maximum reach (680 mm). Then to keep the arm off the floor and avoiding collision, a minimum height was hardcoded as 250 mm and to keep the arm from reaching straight up and risking a singularity a maximum height was hardcoded as 750 mm. The last catch point limitation lies in the catch angle which is established to fall within the range $\pm 45^\circ$. There are a couple reasons for this the main one being time. If the angle range is much larger than this the Franka might have to swing all the way around itself to catch the ball which when running the simulation in real time isn't feasible if launched several times in a row on opposing sides. The other reason is to avoid possible collision with the arm that would derail the robot and the ball's trajectory.

- Launch Point Limitations: The launch point is far less limited but is narrowed in order to make the catching easier. The hardcoded radius the ball must be launched from is 2500 mm and the height must be 800 mm. This is to ensure that the ball isn't coming in too flat for the the arm to catch and too fsat for the arm/cameras to react. The last limit set is a launch angle range within $\pm 30^\circ$ this is so that the ball stays roughly infront of the Franka when launching and fits within the already made $\pm 45^\circ$ catch angle.

*Added Noise & Jitter*

  


#### Tracking the Ball
- [Original Computer Vision Ball Tracking](computer_vision.py)

The general method of tracking the ball has three main steps: 
1. Use two perspective cameras to estimate the 3D world-position of the ball in real time.
2. Using multiple measurements of position over time, estimate the trajectory of the ball and choose a catch location to pass to robot control methods



*Initialization*

  Within the simulation scene, there are two perspective cameras observing orthogonal planes of the simulation (orthogonality is not required, but seemed to be more error tolerant). In our simulation, one camera observes the XY plane (Camera_XY) and the other observes the XZ plane (Camera_XZ). During initialization of the script, the following are calculated for each camera:

The field of view (perspective angle $\alpha$), as well as Width ($W$) and Height ($H$) in pixels of each camera is pulled from CopelliaSim. The horizontal and vertical focal lengths ($f_x, f_y$) are calculated by:

$$
\begin{align}
f_x &= \frac{W}{2\text{tan}(\alpha/2)} \\
f_y &= \frac{H}{2\text{tan}(\alpha/2)} 
\end{align}
$$

Using the center of each image ($C_x, C_y$), the intrinsic camera matrix ($K$) for each vision sensor can be calculated:

$$
K = 
\begin{bmatrix}
f_x & 0 & C_x \\
0 & f_y & C_y \\
0 & 0 & 1
\end{bmatrix}
$$

Lastly, we can directly pull the transformation matrices between each camera and the world-frame (${}^{\text{world}}T_{\text{cam}}$) using the function 'sim.getObjectMatrix.' Notably, specifically the rotation matrix (${}^{\text{world}}R_{\text{cam}}$) within this transformation is saved for later usage, which is the upper-left 3x3 portion of ${}^{\text{world}}T_{\text{cam}}$.

*Estimating the Position of the Ball*
  
  Within computer_vision.py, during each cycle of the main loop, the following actions are performed in order:
- Pull the images from each camera and reformat the data (using 'get_camera_image' function)
- Threshold the images on the color red (using 'threshold_RGB' function in my_functions.py')
- If there is any red, compute the centroid. ($c_x, c_y$) of red pixels in each image (using 'get_pixel_centroid' function in my_functions.py')
- If a red centroid exists in both camera frames: for each image, calculate the direction ($\vec{d}_{\text{cam}}$) of a ray passing from the camera origin through the position of the object via:

$$
\vec{d}_{\text{cam}} = K^{-1}
\begin{pmatrix} 
c_x \\ 
c_y \\ 
1 
\end{pmatrix}
$$

  Then rotate each to obtain the direction in world-frame:

$$ \vec{d} = {}^{\text{world}}R_{\text{cam}} \vec{d}_{\text{cam}} $$

Using the known position of each camera, and the two direction vectors associated with each cameras image of the ball, 'position_best_guess' from my_functions.py is ran. Ideally, the two rays should intersect at the position of the ball, but computationally this is not helpful. Instead, 'position_best_guess' parameterizes the two rays (from cam-origins through the ball), and minimizes a distance function across the rays to find the point closest to intersection. This produces two position guesses of the ball. These are averaged to produce an estimate of the 3D position of the ball in world-frame. 

![Position Estimation Diagram](perspective_image.png)

This section of the code will store the calculated positions of the ball and the simulation times in a list that lives outside of the loop for usage later.

*Estimating the Trajectory of the Ball*

With the assumption that gravity is the only force acting on the ball, once a time-series of two positions of the ball are calculated, the entire trajectory can be estimated. The first goal is a parameterization in the following form:

$$ \vec{x}(t) = \vec{x}_0 + \vec{v}_0 t + \frac{\vec{g}}{2} t^2 $$

The initial position is simply the first measurement in the time series, and gravity is known, so only the initial velocity must be calculated. Considering the deltas between these two positions ($\Delta x, \Delta y, \Delta z, \Delta t$), the initial x and y velocities are simple to calculate:

$$ 
\begin{align}
v_{0_x} &= \frac{\Delta x}{\Delta t} \\
v_{0_y} &= \frac{\Delta y}{\Delta t}
\end{align}
$$

The initial z velocity can also be directly calculated by:

$$ v_{0_z} = \frac{\Delta z + \frac{g\Delta t^2}{2}}{\Delta t} $$

This completes the parabolic parameterization of the ball's trajectory. Given a target catch height $h$, now must simply solve the following system:

$$ h\hat{z} = \vec{x}_0 + \vec{v}_0 t + \frac{\vec{g}}{2} t^2 $$

If this system has a solution (if the ball ever reaches the target height), then we notably take the larger solution (later in time) in order to catch the ball on its descent. Passing this time value back into the parameterization outputs the target catch location in the world frame. 

-- RAP209

### Part 2: Catching the Ball and Repeating

```mermaid
flowchart TB
    subgraph PART2 [Part 2: Catch and Repeat]
        direction LR
        IK[Inverse Kinematics<br/>simIK.findConfig] -->|7 joint angles| TRAJ[Jerk-Limited Trajectory<br/>sim.moveToConfig]
        TRAJ -->|joint target positions each step| ARM[Franka Arm and Basket]
        ARM -->|current basket position| PC[Proportional Position Correction<br/>+ Basket Orientation getOrientation]
        PC -->|corrected target pose: position + rotation| IK
    end
 
    PART1 -->|catch point x, y, z + catch time;<br/>int32 signal 'move' = 1;<br/>updated estimates each frame| PART2
```

#### Designing and Attaching the Basket
- ADD SOLIDWORKS FILE HERE

talk about how you designed it and why you designed it that way here (HMN39)

talk about how you went about attaching the basket to the end effector here (HMN39)

##### Limitations
include where you may have struggled and SPECIFIC DIMENSIONAL limitations. Justification for why we went with the size basket we went with (HMN39)

#### Orientation Angle 
- Is there a script for this? (KSG84 once you comment your code or like label anything ever I can write this)

Why this was necessary here?

The best way to catch the ball would be to turn the basket towards the direction that the ball would travel in. That way, we are able to catch the ball traveling in flatter trajectories rather than just high-arching ones if we only kept the basket pointing straight up. It allows us to directly calculate the required pose of the basket and capture the general trajectory of the ball and place the robot and angle the basket in roughly the right area for interception, before making more fine adjustments later.

How we chose to tackle this problem here. Also like in a physics lab report from freshman year show all of your equations used to get to where you got.

0. Set Franka to elbow-down Configuration
The Franka is predefined to be in an elbow-up configuration. For our robot catcher to work, the basket needs to be pointing in the upper half of the z-plane, requiring a switch from elbow-up to elbow-down configuration. The first step is simply to flip the orientation of the end effector by multiplying the current pose matrix of the Franka by a 180 degree rotation to have the end effector pointing upwards for the entirety of the simulation.

1. Find z'-axis pointing basket towards the ball
To orient the center of the basket's opening to the center of the ball, we can simply find the distance between the two by subtracting their position vectors. This gives a vector that points directly from the basket's center towards the ball. Once we normalize this vector by dividing it by its magnitude, we are able to define a new z'-axis of the basket that is aligned with the ball.

2. Find the x'-axis
Now that we have a newly defined z'-axis for the basket in terms of where the ball is, the next step is to define the other two axes. We know all three axes are perpendicular to each other, so we simply take the cross product of strategically chosen vectors to find these perpendicular vectors. If we take the z vector relative to the world frame, u = <0, 0, 1>, we can take the cross product of this vector with our determined z' vector to find the perpendicular x'-axis of the basket. We can use this definition of u because the cross product will always return a perpendicular vector as long as two vectors are not parallel, and it is not possible for our z' vector to be parallel because that would mean there is no x or y motion, only z, which is false because we are launching a ball towards the Franka. Thus, normalizing the cross product of u and z' will give us our x'-vector.

3. Find the y'-axis
Lastly, we need to find the third and final axis of the basket: the y'-axis. To do this, we simply just need to take the cross product of z' and x'. We do not need to normalize because they are already unit vectors and thus their cross product will also be a unit vector.

4. Put into a 3x4 Pose Matrix
Now that we have all the x', y', and z' axes defined, as well as the position of the target object, we can create a 3x4 matrix representing the orientation we need to angle the basket in the correct way. Each column of the matrix represents the x', y', and z' vectors and the last column is the x, y, and z coordinates of the ball.

5. Transform into a 1x7 array for sim.setObjectPose()
The command sim.setObjectPose() takes a 1D array of the object's x, y, z positions and 4 quaternion angles that represent the orientation of the object. We can transform the 3x4 pose matrix from step 4 into a 1D array of these 7 values by using the function sim.matrixToPose(). Since we only want to orient the angle of the robot, we reset the x, y, and z position to be the current position of the tip of the robot received from sim.getObjectPosition(tip) in the world frame, so that we are able to rotate the basket towards the ball while keeping the position in the same place.

##### Limitations
Here, does this get stuck in singularity? Give us less reach on the robot? Or are there no limitations truly with this configuration and we're golden.


#### Inverse Kinematics (KSG84)
- [Inverse Kinematics Solver](IK_solver.ttt)

How it works, inputs and outputs. What it takes from Reid's code and how it works within yours

Why this is the necessary approach? what adavntages does IK solving offer that other solutions don't. Also like in a physics lab report from freshman year show all of your equations used to get to where you got.


##### Limitations

Where does this robot get stuck? does it?  how fast can the joints move, did we have to slow the ball down or increase it's arc to give the robot more time to adjust?

super important here, we need data and some charts/graphics. Chua has emphasized the importance of figures in this markdown and in our presentation. Even if the figures are fake let's produce one and talk with confidence. 

### Proportional Control
- section of script

What this does and why it is necessary. He said the other option was Alpha-beta filtering so let's talk about why you chose proportional control and how this is outside the scope of the class. Talk about how it works in conjunction with Hoang's basket and camera placement (HMN39 & KSG84) Also like in a physics lab report from freshman year show all of your equations used to get to where you got.


#### Limitations

Where might this fail how might this not work?
(rap209) -- If the estimated catch position is within the arm, it might tweak. 

## Results

Experimentation and Demo videos (Alex will fill in but after limitation sections are complete and we might have todo some of it together on Sunday night or something if the entire system isn't together by Saturday Night when im working on this)

## Conclusion

We designed, built, and tested a ball-catching system that links stereo computer vision, projectile prediction, inverse kinematics, and trajectory generation into a task oriented system. Two cameras triangulate the ball's position, a ballistic model predicts where it will cross a certain catch height, and a the Franka arm moves its basket to that point in an elbow down configuration. A proportional controller then keeps correcting the basket's position as new estimates arrive, while the opening stays aimed along the ball's approach direction.  (alt130 testing results) one or two sentences with the key quantitative result, The system caught X% of reachable launches, and least-squares fitting reduced prediction error by Y% compared with the two-point baseline.

### Future Work

- **Smarter catch point.** Choosing the catch point by optimizing over reachability and arrival time, instead of fixing $h = 0.5$ m, would enlarge the set of catchable launches.

- **More robust detection.** Red thresholding works in a clean simulated scene but would be fragile under real lighting or clutter like in a real world scenario. Shape-based or learned detectors would generalize better.

- **Real hardware.** Running the same pipeline on a physical Franka with real cameras would add calibration error, latency and motor dynamics that the simulation leaves out.

 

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
