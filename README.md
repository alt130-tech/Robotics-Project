# ECSE 373 Final Project Fall 2026: Catch That Ball

## Team Members and Roles

**Reid:**
- Responsible for working through camera-vision and mid flight ball positioning to feed predictive path planning and inform the inverse kinematics of the basket
  - Camera-vision includes establishing camera locations and getting proper view of ball, calculating the centroid of the ball, using kinematics and estimation to find position at .5 m off the ground
- Responsible for collaborating with Alex to use her ball launching code and establised scene to adapt his camera vision and tracking code so that they work together in Lua and Python
- Responsible for collaborating with Krish to ensure that his tracking/predictive code can actually feed Krish's part useable information

**Hoang:**
- Responsible for 3D-modeling the basket in SolidWorks for the flying ball to be caught and land in.
- Responsible for connecting the basket to the end effector of Franka robot and configure to basket to follow the robot's movements.
- Responsible for placing a vision sensor in the basket (tip of Franka arm, or basket) in order to track down the ball's trajectory and movements.
- Responsible for collaborating with Krish on the vision sensor at the end effector (tip of Franka arm, or basket) and writing the code that approximately calculate and output the object's x,y and z coordinates on the camera frame and the world frame.

**Krish:**
- Responsible for orienting the end effector so that the basket is always up-right so the ball can be caught if thrown within the vicinty of the basket
- Responsible for working through the inverse kinematics required to position the robot where it needs to be according to predictive path planning 
- Responible for collaborating with Reid to take the information that Reid gathers about the position of the ball to move the basket to where the ball will land
- Responsible for basket camera tracking and updating the position of the ball as it gets closer and proportional control

**Alex:**
- Responsible for writing the ball launching code and adding noise so that the ball acts as if there is a wind acting against it
- Responsible for collaborating with Reid to incorporate his camera vision and tracking code with her scene so that they work together in Lua and Python
- Responsible for collaborating with Hoang to establish when the ball collides with the basket and will be considered caught so that she can keep the ball regenerating
- Responsible for documentation and writing/organizing the final written report and presentation
- Responsible for final testing and data collection

## Introduction
### Motivation
This project was chosen for it's integration of multiple topics from our class. For a robotic system to catch a randomly moving object there are a lot of things that must happen in order for this complex task to succeed. The system must be able to first percieve the ball, then it must be able to predict its motion from noisy measurments, and then move to the right location before the ball gets there - all of this must happen in under a couple seconds. An error in any of these areas could cause the robot to miss catching the ball. We will call this a successful robot if it can achieve ~75% accuracy in catch rate.

Using an integration of concepts that we learned in ECSE 373 we will successfully complete this task.
| Course Concept | How We Use It | Where We Use It | 
|---|---|---|
| **Computer vision and camera models** | RGB color detection and differentiation, pixel centroid detection, and the pinhole matrix built from each camera's field of view and resolution | [Computer Vision](computer_vision.py) |
| **Coordinate frames and homogeneous transforms** | Rotating camera rays into the world frame; expressing target poses in the robot base frame; building a rotation matrix for the basket orientation | - [Inverse Kinematic Solver](FrankaCodeFinalVersion.ttt)  - [Computer Vision](computer_vision.py) |
| **Inverse kinematics** | Solving for a 7-joint configuration that reaches a full 6-DOF target pose using `simIK` | [Inverse Kinematic Solver](FrankaCodeFinalVersion.ttt) |
| **Trajectory generation** | Velocity-, acceleration- and jerk-limited joint motion using `sim.moveToConfig` | [Inverse Kinematic Solver](FrankaCodeFinalVersion.ttt) |

However, we also go beyond the scope of what we learned to integrate in ECSE 373 by utilizing proportional control. After the arm reaches the predicted catch point, a proportional controller keeps nudging the basket toward the latest ball estimate. This corrects prediction errors and sensor noise so the ball lands in the center of the basket. We also are utilizing stereo triangulation by using two overlapping camera rays to track the ball's constantly changing depth.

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

Within each of these sections there were many different files and steps necessary to ensure that they would work not only individually, but as one homogenous project.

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
- [Ball Launching Code](FrankaCodeFinalVersion.ttt)

The goal of this portion was to establish a ball that will launch repeatedly and semi-randomly so that the Franka will have to move to the where the ball will end up in order to catch the ball. 

*Initialization*

  Within the simulation scene, there is a fully red (0,0,255) ball placed at the edge of the scene aligned with the robot when 'facing' the x direction. 

*Semi-Randomization*

  The ball must be launched semi-randomly so that it's orginial trajectory still lies within the range of the Franka's rated reach limits. The velocity is calculated by working backwards from a random start and finish point for the ball and a set flight duration. This is caluculated by:

  $$
  v_0 = \frac{(p_x - p_0)}{t} - \frac{1}{2}gt
  $$

- Catch Point Limitations: Reading the rated limits of the Franka establishes a maximum reach of about 855 mm so every $$p_x$$ value must be a fraction of this value as to not land at an impossible point. And then after experimentation it was observed that at a very small catch radii the Franka exprienced singularities and joint limits, as well as the occasional self-collision. In order to combat these issues we established a minimum catch radius of a little less than half the maximum reach of the arm (380 mm). These issues can also occur too far from the base of the arm, so in order to combat this a maximum radius was also established at about 80% of the maximum reach (680 mm). Then to keep the arm off the floor and avoiding collision, a minimum height was hardcoded as 250 mm and to keep the arm from reaching straight up and risking a singularity a maximum height was hardcoded as 750 mm. The last catch point limitation lies in the catch angle which is established to fall within the range $\pm 45^\circ$. There are a couple reasons for this the main one being time. If the angle range is much larger than this the Franka might have to swing all the way around itself to catch the ball which when running the simulation in real time isn't feasible if launched several times in a row on opposing sides. The other reason is to avoid possible collision with the arm that would derail the robot and the ball's trajectory.

- Launch Point Limitations: The launch point is far less limited but is narrowed in order to make the catching easier. The hardcoded radius the ball must be launched from is 2500 mm and the height must be 800 mm. This is to ensure that the ball isn't coming in too flat for the the arm to catch and too fsat for the arm/cameras to react. The last limit set is a launch angle range within $\pm 30^\circ$ this is so that the ball stays roughly infront of the Franka when launching and fits within the already made $\pm 45^\circ$ catch angle.

*Added Noise & Jitter*

- Noise: The noise was put on the ball's velocity. It was set to give a 3% standard deviation. This is so that 99.7% of launches are within $$\pm 9$$% of their planned speed from the above random launch. This standard distribution was used instead of a flat one to ensure that small errors occur more often than large errors but large errors are still possible. This is to help simulate the typical behavior of a real-life ball launch/pitch machine. From the noise alone this ensures the ball will fall 10-40 cm off of it's calculated end poistion. This is to give the proportional control a reason for being.

- Jitter: The jitter added is to simulate a random wind force. At everytime step (dt = 10 ms) there is a force applied ($$.3 \frac{m^2}{s}$$) which is about 3% of gravity and it lasts for about .3 seconds so over a flight it can move the ball anywhere from 15 to 35 centimeters off of it's calcualted landing location. This jitter is important because it simulates what may occur in real-life and it challenges the computer vision and proportional control to truly contribute to the robot's final end effector location.

*Failure Cases and Overall Experimental Limitations*

- In 100 times running the calculations and taking into account random noise and jitter values effect on end-position there were 2 times the ball ended up outside of the reach of the Fanka. This gives a 2% error rate where the ball will be launched with all of these precautions in place and still not be able to be caught.

- In another 100 times running the calculations and taking into account random noise and jitter values effect on end-position there were 9 times where the ball ended up at a distance greater than 80% of the arm's reach. This doesn't necessarily mean that the ball is impossible to catch but because the radius and height maxes are set individually it could indicate that the shoulder will enter a singularity trying to catch these balls.
  
  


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
- If a red centroid exists in both camera frames: for each image, calculate the direction (${}^{\text{cam}}\vec{d}$) of a ray passing from the camera origin through the position of the object via:

$$
{}^{\text{cam}}\vec{d} = K^{-1}
\begin{pmatrix} 
c_x \\ 
c_y \\ 
1 
\end{pmatrix}
$$

  Then rotate each to obtain the direction in world-frame:

$$ \vec{d} = {}^{\text{world}}R_{\text{cam}} {}^{\text{cam}}\vec{d} $$

Using the known position of each camera, and the two direction vectors associated with each cameras image of the ball, 'position_best_guess' from my_functions.py is ran. Ideally, the two rays should intersect at the position of the ball, but computationally this is not helpful. Instead, 'position_best_guess' parameterizes the two rays (from cam-origins through the ball), and minimizes a distance function across the rays to find the point closest to intersection. This produces two position guesses of the ball. These are averaged to produce an estimate of the 3D position of the ball in world-frame. 

![Position Estimation Diagram](ImagesInMD/perspective_image.png)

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

*Technical Limitations*
- Visibility: This method requires both vision sensors to concurrently be able to see the ball for two frames in order to estimate the trajectory. If the ball is not able to be seen early in its flight, the robot arm may not be able to react in time.
- Catch-Location Errors: Likely due to the centroid-finding being prone to slight error, the predicted catch location of the ball has been observed being off by up to about 0.1m. This is typically not a problem due to other measures being taken, but, theoretically, if the error bumps the prediction outside of the robot's reach, the inverse kinematics will fail entirely.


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
- [Basket Model](https://github.com/alt130-tech/Robotics-Project/blob/13cb8d5f1ff8e4fa23b30b973ba4cfd70ee49691/Basket_SolidWorks_Files/Basket_Model_V3.stl)

**Basket 3D-Design in OnShape**

<img width="662" height="587" alt="image" src="https://github.com/user-attachments/assets/c0ef697a-8445-4efb-9cf7-ea499719128d" />


**Basket design application to the Franka**

<img width="682" height="625" alt="image" src="https://github.com/user-attachments/assets/6b912502-c261-408a-94ef-746a038881d2" />

**Dimensions**

| Parameter | Value |
|---|---|
| Tube outer diameter | 30 mm (matches the Franka end-effector) |
| Hexagon width (flat-to-flat) | 85 mm |
| Basket depth | 24 mm |
| Wall thickness | 4.25 mm |

**Physics Setup**

In our CoppeliaSim scene, the basket is set as a respondable and dynamic object. It is kept respondable in order for the ball itself to actually land inside of the basket and not clip through it. In addition, we have also make a small and insignficant gap between the basket bottom and the robot arm itself in order to avoid the basket colliding with Franka's own links.

**Overall Design**

The basket is designed as a short nudge tube with a same diameter of the Franka's end-effector arm's diameter in order to easily attach it with the robotic arm without looking too jarring. For the basket part that actually will catch and contains the flying ball, it is designed with a hexagonal shape in 2D space and extended it with a hollow interior in 3D space such as the image above. This shape is mostly for helping the ball to be stable inside of the basket, and the part itself is large enough in order to account for the errors of the ball calculation, while not too large that it could significantly affects the movement of the Franka robotic arm.

To attach it to the end-effector, we first made the basket alongside with a camera attached to it become a child component of the tip of the Franka's arm, and after the which, we moved the basket close to the robotic arm and inch it closer to the cylindrical shape to make it "attach" the robotic arm. But due to the basket itself is collidable, we made it just slightly hovering over it with a very small gap in order to emulate as if it is a part of the robotic arm.

##### Limitations
Due to CoppeliaSim being not consistent and gimmicky while importing the 3D-designed .stl file into the scene itself, it is quite hard to match the basket size with the robotic arm initially by changing up the 3D design file itself on OnShape, so the scaling object function in CoppeliaSim must be used in order to match the basket size with the robot arm size.

The basket itself must be large enough for it to comfortably catch the ball, meaning that the margin of error to catch the ball from the calculations is high enough where Franka doesn't have to be high precise in its movements. But the basket also has to be small enough where it doesn't significantly interferes with the robot arm's movement, as the basket itself is a collidable object.

#### Inverse Kinematics
- [Inverse Kinematics Solver](FrankaCodeFinalVersion.ttt)

In order to catch a ball that is launched you need to know where the robot should go to make the catch and then tell it to go there. To solve this problem, we used an IK solver because that is exactly what IK is built to do. Using a prebuilt IK solver from Lab 7, we have a pre-initialized IK environment that mimics the real world and allows us to create target positions for where the robot can reference and move towards in the real world. Using the predicted trajectory and calculated landing position of the ball described earlier, we need to convert the position from the task space into the joint space to be able to tell the robot how it needs to rotate its links to reach the predicted position. Thus, the inverse kinematics solver has two different parts:

1. Position IK
   - Plans and executes the correct pathway to get to the predicted position of the ball when launched
2. Orientation IK
   - Plans and executes the correct pathway to orient the basket towards the center of the ball for highest chance of interception
  

#### Position IK
To solve for the position IK, we place a dummy object at the predicted interception spot of the ball and the basket. Once we can then use the sim.getObjectPosition() function for the dummy to get the interception position into a form that the Franka will be able to understand. We then set the position of the target interception point in the IK world so the Franka can see it and in the real world so we can see it in real time. Then we ask for the Franka to find a valid configuration of joint movements to be able to reach the target destination and then execute it once a valid route has been found. 

![IK Solver Code Block](ImagesInMD/CodeBlock.png)

##### Limitations
There are several limitations to implementing the IK solver in this manner. For one, the Franka's range of motion constrains the possible catchable balls to within a region of roughly 0.855m away from the center of the base. Thus, if a ball is predicted to land outside of this range, Franka will not be able to produce a valid configuration to get to the ball. Another issue is that we need to take into account where the Franka will intercept the ball. If the ball is constrained to land within a region the Franka could reasonably get to, there are still many different points on the ball's trajectory that the Franka could still intercept it. Thus, we hardcoded a height level that the Franka will only catch the ball at once it reaches the plane to simplify using the IK solver as much as possible. A further limitation is just how fast we are able to physically move the Franka to the target position. Setting the joint speeds, accelerations, and jerks are all very tricky and need to be very fast in order to catch the ball within a second of it being launched and some of that time being used to first calculate its trajectory. Thus, the speeds set in order for the Franka to be able to catch the ball in this simulation may not accurately represent what is possible in the real world outside of simulation. 

#### Orientation Angle IK
The best way to catch the ball would be to rotate the basket towards the direction that the ball would travel in. That way, we are able to catch the ball traveling in flatter trajectories rather than just high-arching ones if we only kept the basket pointing straight up. It allows us to directly calculate the required pose of the basket and capture the general trajectory of the ball to place the robot and angle the basket in roughly the right area for interception, before making more fine adjustments later through a proportional controller.

To solve for the orientation angle, we first have to initialize Franka into an elbow-down configuration so the basket is pointing up. Its default position is elbow up, thus to change this, I hardcode a home configuration for Franka at the pose


$$
\begin{bmatrix} 0.0 & 0.45 & 0.0 & -1.85 & 0.0 & 2.25 & 0.0 \end{bmatrix}\
$$

and then looped through each of the 7 joints to set their new positions in regards to the new home configuration. 

The next step is to point the vertical axis, z', of the basket towards the center of the ball. In the elbow-down configuration, the z' axis is parallel to the z-axis of the world frame. To orient it towards the ball, we need to find a vector that points from the center of the basket to the center of the ball. We can do this by simply finding the distance between the two points and normalizing the resulting vector into a unit vector pointing in the direction we want:

$$
\begin{bmatrix}
x_{target} \\
y_{target} \\
z_{target} 
\end{bmatrix} -
\begin{bmatrix}
x_{basket} \\
y_{basket} \\
z_{basket}
\end{bmatrix}
\= 
\begin{bmatrix}
x_{dir}\\
y_{dir} \\
z_{dir}
\end{bmatrix}
$$

$$
\vec{\lambda_z} \= \frac{\begin{bmatrix} x_{dir} & y_{dir} & z_{dir} \end{bmatrix}^T}{||\begin{bmatrix} x_{dir} & y_{dir} & z_{dir} \end{bmatrix}||}
$$

Now that we have the z' axis defined, the next step is to find the other two remaining axes to define the orientation of the basket. We know that because all 3 axes are perpendicular to each other, all we need to do is find the cross product of strategically chosen vectors to find the x' and y' axes. If we take the z vector from the world frame and initialize it as

$$u \= \langle 0, 0, 1 \rangle$$

then we can take the cross product of this vector and the z' vector from the basket to find a perpendicular vector in the x' direction. We can use this definition of u because the cross product will always return a perpendicular vector as long as two vectors are not parallel, and it is not possible for our z' vector to be parallel because that would mean there is no x or y motion, only z, which is false because we are launching a ball towards the Franka with xy movement. Thus, normalizing the cross product of u and z' will give us our unit x'-vector.

$$
\vec{x} \= \vec{u} \times \vec{\lambda_z}
$$

$$
\vec{\lambda_x} \= \frac{\vec{x}}{||\vec{x}||}
$$

Lastly, we need to find the y' axis and all we need to do for this is to find the cross product of z' and x'.

$$
\vec{\lambda_y} \= \vec{\lambda_z} \times \vec{\lambda_x}
$$

We do not need to normalize this vector because the cross product of two unit vectors is also a unit vector. This after this step, we have defined the new set of axes for the basket based on its orientation from the ball. Our x', y', and z' axes are all 3x1 vectors. Combining them with the position of the ball gives us a 3x4 pose matrix that defines the required orientation of the basket to point towards the current position of the ball. 

$$
\begin{bmatrix}
\lambda_{x1} & \lambda_{y1} & \lambda_{z1} & P_{target,x} \\
\lambda_{x2} & \lambda_{y2} & \lambda_{z2} & P_{target,y} \\
\lambda_{x3} & \lambda_{y3} & \lambda_{z3} & P_{target,z}
\end{bmatrix}
$$

Lastly, to be able to use this 3x4 pose matrix, we need to turn it into a form that is easily read by coppeliasim. The way that the IK solver has been developed to update is pose is through the sim.setObjectPose() command, where the argument of the function is a 1D array of 7 values:

$$ \langle x, y, z, qx, qy, qz, qw \rangle$$

where x, y, and z define the position of the object in the world frame and the remaining 4 quaternion angles define the orientation of the object. We can use the function sim.matrixToPose() and pass in our pose matrix as an argument to transform our 3x4 matrix into a 1D array as represented above. Since we only want to update the orientation of the basket because we already moved its x, y, and z position, we can reset the first 3 values in the array to be the current x, y, z position of the tip:

##### Limitations
There are some limitations to how far the wrist of the robot will be able to rotate since the basket is a real object that may collide with the rest of the robot arms depending on its path of travel. To work around this, we tried to make the basket as small as possible to avoid having to deal with any of these collision problems with the IK solver. 

#### Camera Vision on End Effector
- [Camera Vision on End Effector code](https://github.com/alt130-tech/Robotics-Project/blob/b71391615fbedd9824e27dd9663f897c7c13eccd/Basket_SolidWorks_Files/VisionBasket.lua)

*Initialization*

On start-up (`sysCall_init`), the script grabs the vision sensor attached to the basket (`/Franka/connection/Basket_Model_V3/visionSensor`) and sets the detection parameters: a pixel counts as "ball" if $R \geq 150$, $G \leq 100$ and $B \leq 100$, and a detection is only accepted if at least `MIN_PIXELS` = 20 pixels pass. The latest world-frame ball position is stored in `worldPos`, which starts as `nil` until the ball is first seen.

*Sensor Setup*

| Parameter | Value |
|---|---|
| Resolution (W x H) | 256 x 256 px |
| Perspective angle | 60° |
| Mounting | Child of the basket, nudged from the tip, with inside facing away the Franka |
| Callback | `sysCall_vision`, runs every 100 ms |

Depth is requested in meters with `sim.getVisionSensorDepth(sensor, 1)` (the `1` flag returns absolute depth rather than a normalized 0-1 value), so $Z_c$ is a real distance along the camera's optical axis.

*Interface to the Controller*

The function `getWorldPos()` returns `worldPos`. The Franka controller calls it every control cycle (see Proportional Control below). If it returns `nil`, no valid detection exists yet and the controller skips that cycle. `worldPos` is only updated when the depth at the centroid is finite and positive ($0 < Z_c < \infty$), so a bad depth reading never overwrites the last good estimate.

Putting a vision sensor directly on the basket gives the Franka local, real-time visual feedback from the moving end-effector rather than relying solely on external world-frame coordinates. When the basket moves, its camera moves with it and measures the red target relative to the sensor's current viewpoint and depth buffer, making close-range tracking and interception possible without hardcoding static world targets.

We use direct RGB thresholding with image moments and depth back-projection here instead of heavier learning-based detectors or multi-target filters because a bright red ball against a contrasting background is fast to segment in Lua on every vision callback (sysCall_vision). Paired with depth from sim.getVisionSensorDepth, this gives a direct 3D camera-frame point (Xc, Yc, Zc) with low latency and minimal overhead.

This also extends beyond standard robotics class exercises where object coordinates are handed to you directly in the world frame. Here, the script extracts pixel centroids from raw image arrays, back-projects them using perspective camera geometry and depth, and transforms the resulting 3D point into world coordinates (getWorldPos) so the controller can track a moving object live.

#### Work-flow
In each vision callback, the script loops through every pixel in the unpacked RGB image buffer to find regions that match the target red ball. For a pixel at column $x$ and row $y$, the script computes its 1-based position in the flat array as $idx \= (y \cdot W + x) \cdot 3 + 1$ and checks whether the red channel is bright enough while green and blue stay low:

$$
\begin{aligned}
R &\geq R_{\min} \\
G &\leq G_{\max} \\
B &\leq B_{\max}
\end{aligned}
$$

Every pixel that passes the red threshold is treated as part of the target object with a binary weight of $1$, allowing the script to accumulate spatial moments across the image. Once the total pixel count $M_{00}$ reaches at least MIN_PIXELS, it divides the first-order sums by $M_{00}$ to locate the 2D center of the red blob in pixel coordinates:

$$
\begin{aligned}
M_{00} &= \sum 1 \\
M_{10} &= \sum x \\
M_{01} &= \sum y
\end{aligned}
$$

$$
\begin{aligned}
c_x &= \frac{M_{10}}{M_{00}} \\
c_y &= \frac{M_{01}}{M_{00}}
\end{aligned}
$$

With the 2D centroid $(c_x, c_y)$ known, the script looks up the corresponding depth value $Z_c$ from the vision sensor's depth buffer at the rounded integer pixel $(\lfloor c_x \rfloor, \lfloor c_y \rfloor)$. Using the sensor's vertical field of view $\theta_{\text{fov}}$ and image center $(u_0, v_0) = (W/2, H/2)$, it converts pixel offsets and depth into a 3D point in the camera's coordinate frame (flipping $c_y$ so positive $Y_c$ points upward in the camera view):

$$
f_x = f_y = \frac{H}{2\tan(\theta_{fov}/2)}
$$

$$
\begin{aligned}
X_c &= \frac{(c_x - u_0)Z_c}{f_x} \\
Y_c &= \frac{(v_0 - c_y)Z_c}{f_y}
\end{aligned}
$$

Because the vision sensor moves along with the basket, its local camera coordinates must be translated into the global world frame before another script can use them consistently. The script pulls the camera's world transformation matrix $T_{\text{world,cam}} = [R_{\text{world,cam}} \mid \mathbf{t}_{\text{world,cam}}]$ and rotates and shifts the camera-frame vector $\mathbf{p}_c = [X_c,\; Y_c,\; Z_c]^T$ into world coordinates:

$$
p_w = 
\begin{bmatrix}
 X_w \\
 Y_w \\
 Z_w
\end{bmatrix}
\=
R_{world,cam}
\begin{bmatrix}
 X_c \\
 Y_c \\
 Z_c
 \end{bmatrix}
 \+ t_{world,cam}
$$

Inside the Franka controller loop, the script fetches the latest world-frame ball position $`\mathbf{p}_{\text{w}}`$ via `getWorldPos()` and converts it into the robot base's local coordinate frame. It does this by taking the inverse of the robot base's world matrix, $T_{\text{world,base}}^{-1}$, so that all distance and workspace checks are measured directly relative to where the Franka is mounted:

Next, the controller checks where the basket currently is in the base frame ($`\mathbf{p}_{\text{tip}}`$) and subtracts it from the ball's base-frame position to find the error vector and overall distance$`d`$. Before taking a step, it checks whether the ball is already close enough to count as caught ($`d \le 2r`$) or has dropped near the floor ($`Z_w \le 0.1\ \text{m}`$), breaking out of the loop if either stop condition is met:

```math
e_x = X_b - x_{\text{tip}}, \quad e_y = Y_b - y_{\text{tip}}, \quad e_z = Z_b - z_{\text{tip}}, \qquad d = \sqrt{e_x^2 + e_y^2 + e_z^2}
```

When the distance error $d$ is larger than deadband, the controller multiplies each error component by the proportional gain $k_p$ and clamps each increment to $[-\Delta_{\max}, \Delta_{\max}]$ so a single tick never commands an overly aggressive jump. It then adds that step to the current tip position to get $`\mathbf{p}_{\text{next}}`$ and scales it radially if its norm exceeds $`r_{\max}`$ (`maxReach`), ensuring the target stays inside the Franka's reachable workspace:

$$
\Delta x = \text{clamp}(k_p e_x, -\Delta_{max}, \Delta_{max}), \quad
\Delta y = \text{clamp}(k_p e_y, -\Delta_{max}, \Delta_{max}), \quad
\Delta z = \text{clamp}(k_p e_z, -\Delta_{max}, \Delta_{max})
$$

```math
p_{target} =
\begin{cases}
p_{next}\frac{r_{max}}{||p_{next}||_2}, & ||p_{next}||_2 \ge r_{max} \\
p_{next}, & ||p_{next}||_2 \leq r_{max}
\end{cases}
```

Finally, the controller copies the current joint angles $`\mathbf{q}_{\text{curr}}`$ into the IK environment, sets $`\mathbf{p}_{\text{target}}`$ as the desired target pose, and solves for candidate joint angles $`\mathbf{q}_{\text{next}}`$. Before sending $`\mathbf{q}_{\text{next}}`$ to the motion generator, it checks that every joint's change stays within `maxJointJump` ($`\Delta q_{\max}`$) so task-space motion remains smooth and free of sudden joint flips:

```math
\max_{i \in \{1,\dots,7\}} \left| q_{\text{next},i} - q_{\text{curr},i} \right| \le \Delta q_{\max}
```

##### Limitations
- The imaging from the vision sensor directly affects the latency for the system because the pixel loop ran in Lua code over every single pixel on every single vision call back.
- Because the camera vision threshold was set by only the RGB values of the flying object, it currently assumes that the ball is bright red and it is the only bright red object in view of the vision sensor. This can potentially lead to corruption on the centroid if there are any other red objects in the scene or there are lighting changes.
- Due to depth being read at a single rounded pixel, any kind of noise or a ball that was launched but partially covered or occluded can output a bad $Z_c$ value.
- If the ball moves to a point very close to the vision sensor, it will almost fill the view of the entire image, and the centroid for the ball will shift towards the ball visible parts rather than the true center of the ball.

### Proportional Control
Incorporating a closed-loop proportional controller allows the Franka arm to react smoothly and continuously as new position estimates arrive, rather than committing to a single static target and hoping the ball lands there. Because a thrown ball's observed position can shift slightly across frames due to perception noise or early flight estimates, updating a bounded step each cycle helps the basket steer toward the ball without large amounts of jerk.

We chose this proportional step approach over an alpha-beta filter because a proportional position loop directly regulates error between the basket and the measured ball position with simple, transparent tuning (kp, maxStep, and deadband). An alpha-beta filter estimates smoothed position and velocity from noisy measurements, which adds state-tuning complexity without solving how far or how fast the robot joints should step in a single control tick, whereas clamping kp * error by maxStep gives direct, predictable control over motion smoothness and workspace safety. We also don't really lose the position of the ball during its trajectory, thus making proportional control the simplest and most relevant.

This also goes beyond the standard robotics class setup, where target positions are typically given directly in the world frame. Here, the controller pulls live ball coordinates from a camera script (getWorldPos), transforms them into the robot's base frame, and continuously tracks a moving object in real time rather than moving to a fixed world coordinate.

#### Work-flow
The loop calls getWorldPos on the camera script to get the ball's world coordinates, then uses the inverse of the robot base's world transform (sim.getMatrixInverse) to convert that point into the Franka base frame as (Xw, Yw, Zw).

Compute distance and stop conditions: It reads the current tip pose in the base frame (desired_pose), calculates the 3D position error (ex, ey, ez) and Euclidean distance dist, and exits the loop (break) if the ball is within radius * 2 or has dropped to z <= 0.1 in world coordinates.

Apply proportional step and workspace clamp: When dist exceeds deadband, each axis error is scaled by kp and clamped to [-maxStep, maxStep] (dx, dy, dz). Adding those increments to the current tip coordinates and passing the result through clampToWorkspace(..., maxReach) keeps the next target point (next_pos) inside the Franka's reach limit.

Sync and solve inverse kinematics: The code updates desired_pose with next_pos, copies the current joint angles from simJointHandles into ikJointHandles, sets the target pose in the IK environment (simIK.setObjectPose), and calls simIK.handleGroup (allowError = true) so a valid nearby joint configuration (ctrl_config1) can be read out even near workspace boundaries.

Yield to the simulation thread: If no valid camera position is available yet, it logs a skip message, and at the end of every cycle it calls sim.switchThread() so CoppeliaSim's coroutine and physics stepping continue smoothly.

#### Limitations
Restricting how much the joints can rotate per step (maxJointJump) keeps the basket's path through task space smooth and avoids sudden, erratic wrist or elbow flips, but it also limits how quickly the arm can reorient or traverse larger distances in a single cycle. It also causes the robot to think and go through many configurations before finding one that meets the restrictions on joint rotation before being able to move.

To combat this, we tried to also modulate the step size and proportional constant to get the robot to travel faster to the ball. Because the ball only stays airborne for a short window, reaching the catch point in time required aggressive velocity, acceleration, and jerk limits (maxVel, maxAccel, maxJerk) alongside larger proportional steps (kp, maxStep). However, this introduced noticeable jerkiness into the arm's motion and sometimes caused the ball to be launched back out of the basket due to small movements being super sharp and aggressive.

## Results

When coming to test our final design we found it to have about a 65% accuracy rate when it came to perfect catches. In a series of 150 total catches, all with the same parameters, the Franka with the basket attached caught the ball 97 times. This is less accurate than we were pedicting and hoping for. The videos attached show the arm working for 80% of the small number if trials. It also demonstrates in the python output our real time collection of the centroid's changing position and trajectory caluclation compared to where it actually is. The CoppeliaSim output is the camera from within the basket tracking the ball's centroid location and what feeds our proportional control element. Though in separate videos the outputs are occuring at the same time in real life, just in different windows.

https://github.com/user-attachments/assets/f80b8dc3-9462-4731-9d21-c8f7887b827e


https://github.com/user-attachments/assets/14f34762-c09c-47bc-96f4-5139443d006e

Without the proportional control the catch success rate was under 45%. In 80 trials franka was able to catch 35 balls. We were however concerned that the proportional control was a source of error in our final project. So in order to weigh if the proportional control was a main contributing factor we analyzed it with a plot in CoppeliaSim.

Then to analyze our proportional control to see if this was a measurable source of error, we generated this plot in CoppeliaSim:

![Distance Error Plot](ImagesInMD/DistanceErrorPlot.png)

This plot tracks the distance between the launched ball and the bottom of the basket. The ball is initialized in the scene outside the plane of the world which is why we see a peak at the very beginning. Around 4.5 seconds is when the first ball is actually launched. And we can see as it travels over time, the error gets less and less as Franka starts moving towards it and positioning the end effector towards the ball. Once the ball hits the threshold set for being inside the basket, about a 1 diameter distance away from the bottom, the proportional controller stops moving and waits for the next ball to launch at just before 10 seconds. The decrease in distance showed the basket got quite close to the ball but just missed it, as the distance increases as it hits the ground and rolls away. Then the third ball is launched and caught, as well as the fourth. Looking closer at the end of each peak the smooth curve has a slightly jagged edge, which is the work of the proportional controller making last minute adjustments to better center the ball to the basket. It only comprises a small portion of the graph because of how fast the ball is launched and how little time there is for Franka to configure the path of motion, move there, and then make those fine adjustments. 

This plot called to our attention how little time and not super feasible it was to expect the Franka to move that quickly with 7 DOF and a ball being launched at way too high a velocity. However, when trying to slow that ball down and adhere to the real-time constraint of the project, we were incapable of altering that. So this was the result.

Though this was a source of error, we do not believe it was the main source of error in our data. We believe the main source of error came from a miscommunication between platforms Python and CoppeliaSim when it came to tracking and relaying ball positioning and calculated trajectory and then implementing these values in the scene. Witn more time, exloring this source of miscommunication that led to more error than desired in the final end position of both the basket and the ball would be our next step. We might even try to get the Python code and calculations transerred over to CoppeliaSim to avoid this source of error in general.

These changes might result in a more successful end product. Our team would define successful as and accuracy in catching the ball in >75% of launches.

#### Comparison to Nominal Implementation
The starter design for this was based on imagining a person's arm holding a bucket and moving to catch a ball being thrown towards them. When going through our first iteration of this design, we had a bucket like attachment added to the end effector of the Franka and were not using proportional control. We also had no intention of adding noise to simulate real life. However, upon iterating and looking at current robots that are on the market trying to accomplish similar goals, we decided to make some changes. The first change was switching from the elbow up and bucket configuration to the elbow down and basket configuration. This made it easier to track the ball as it came in and easier to catch. This opened up the path way for proportional control to be implemented. However, without noise, the proportional control would serve little purpose as the trajectory would be predictable and easy to calculate. After implementing these changes the accuracy and catch rate improved from below 50% TO ~65%. Our robotic sysetem began to somewhat match what models already are commercialized. Of course, our model falls behind in that it is only simulated and has little translation to real-world applications, but it's a step in the right direction.

## Conclusion

We designed, built, and tested a ball-catching system that links stereo computer vision, projectile prediction, inverse kinematics, and trajectory generation into a task oriented system. Two cameras triangulate the ball's position, a ballistic model predicts where it will cross a certain catch height, and a the Franka arm moves its basket to that point in an elbow down configuration. A proportional controller then keeps correcting the basket's position as new estimates arrive, while the opening stays aimed along the ball's approach direction. Across 150 launches with identical parameters, the system caught the ball 97 times, a catch rate of about 65%. That is functional, but short of our 75% target.

Testing pointed to two main limitations. First, the ball's launch speed leaves very little time for the 7-DOF arm to plan, move, and make fine corrections; the distance-error plot shows the proportional controller's adjustments squeezed into the last moments of each flight. Second, and we believe more significantly, passing ball positions and predicted trajectories between Python and CoppeliaSim introduced errors in where the basket ended up relative to the ball. As next steps, we would track down the source of this mismatch and consider moving the vision and prediction code into CoppeliaSim itself, removing the cross-platform link entirely. We expect these changes would push the catch rate past our 75% goal

### Future Work

- **Smarter catch point.** Choosing the catch point by optimizing over reachability and arrival time, instead of fixing $h = 0.5$ m, would enlarge the set of catchable launches.

- **More robust detection.** Red thresholding works in a clean simulated scene but would be fragile under real lighting or clutter like in a real world scenario. Shape-based or learned detectors would generalize better.

- **Real hardware.** Running the same pipeline on a physical Franka with real cameras would add calibration error, latency and motor dynamics that the simulation leaves out.

