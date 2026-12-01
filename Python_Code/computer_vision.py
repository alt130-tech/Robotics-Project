import coppeliasim_zmqremoteapi_client as zmq
import matplotlib.pyplot as plt
import numpy as np
import my_functions as func
import ecse373_vision_utils as utils
import scipy.linalg as linalg

# What height we want to catch at
catch_height = .4
# How long to wait after a ball launch before resetting data for the next one (in seconds)
wait_time = 2

# These parameters were pulled from previous assignment, may not be relevant
f = 0.020  # focal length in meters
pixels_per_inch = 560.0165995731867

# initialize connection and object handles!
client = zmq.RemoteAPIClient()
sim = client.getObject('sim')
cameraXY_handle = sim.getObject("/Vision_sensorXY")
cameraXZ_handle = sim.getObject("/Vision_sensorXZ")
# Dummy for visual testing
dummy_handle = sim.getObject("/dummy")
dummy_handle2 = sim.getObject("/dummy2")
# Basket tip handle for error-distance logging
tip_handle = sim.getObject("/Franka/connection")

# Pull perspective camera parameters (should be the same for both cameras)
# Resolutions
res_x = sim.getObjectInt32Param(cameraXY_handle, sim.visionintparam_resolution_x)
res_y = sim.getObjectInt32Param(cameraXY_handle, sim.visionintparam_resolution_y)

# Gravity!
gravity = sim.getArrayParam(sim.arrayparam_gravity)[2]

# For testing purposes, will compare calculations with the actual ball position
ball_handle = sim.getObject("/Ball")

# Pull necessary information about the cameras

# Positions in world frame
cameraXY_pos = sim.getObjectPosition(cameraXY_handle, -1)
cameraXZ_pos = sim.getObjectPosition(cameraXZ_handle, -1)

# Pull world transformation matrices for each camera
T_camXY_world = np.array(sim.getObjectMatrix(cameraXY_handle, -1)).reshape(3, 4)
T_camXZ_world = np.array(sim.getObjectMatrix(cameraXZ_handle, -1)).reshape(3, 4)
# These are just the rotation matrices for each camera
R_XY = T_camXY_world[:3, :3]
R_XZ = T_camXZ_world[:3, :3]


# this will give the image from the camera whenever called
def get_camera_image(sim, camera_handle):
    '''
    This will take in the sim and the cam handle, and output the image in the right format
    Will be repeatedly called in the main loop
    '''
    image, resolution = sim.getVisionSensorImg(camera_handle, 0)
    width, height = resolution
    image = np.frombuffer(image, dtype=np.uint8).reshape(
        height, width, 3
    )
    return np.flip(image, axis=1)  # flip so horizontal matches cam view


def K_matrix(cam_handle):
    '''
    given the camera handle, will return the intrinsic camera matrix
    Using the perspective angle and resolution.
    End goal is to construct a ray from the origin of the camera to the object.
    '''

    # get both resolution params and perspective angle
    W = sim.getObjectInt32Param(cam_handle, sim.visionintparam_resolution_x)
    H = sim.getObjectInt32Param(cam_handle, sim.visionintparam_resolution_y)
    fov = sim.getObjectFloatParam(cam_handle, sim.visionfloatparam_perspective_angle)

    # Center of image in pixels
    cx = W / 2
    cy = H / 2

    # For perspective cam, focal length depends on perspective angle and resolution
    fx = cx / np.tan(fov / 2)
    fy = cy / np.tan(fov / 2)

    K = np.array([[fx, 0, cx],
                  [0, fy, cy],
                  [0, 0, 1]])
    return K


def trajectory_calc(positions, times):
    '''
    The input should be a list of 3D positions of the ball at at least 2 points in time, and a list of those times.
    Paramaterizes the parabolic trajectory of of the ball.

    Want vector coefficients such that at^2 + bt + c gives world position at time t
    c will just be the initial position, a will just be gravity. Must calculate b (initial velocity).

    Returns three vector coefficients [a,b,c]

    NOTE: Assuming that gravity is the only acceleration on the ball
    '''
    # Initial space and time location
    p0 = positions[0]
    t0 = times[0]
    dt = times[1] - t0

    # With no x or y acceleration, these velocities are easy to calculate
    vx = (positions[1][0] - p0[0]) / dt
    vy = (positions[1][1] - p0[1]) / dt

    # Account for gravity in z direction
    vz = (positions[1][2] - p0[2] - .5 * gravity * dt**2) / dt

    # The three vector coefficients
    c = np.array(p0)
    b = np.array([vx, vy, vz])
    a = np.array([0, 0, gravity])

    return [a, b, c], t0


def guess_catchPosition(coeffs, target_height, t0):
    '''
    Given parabolic paramaterization and a target catch height, this will output the time and position where the ball will be
    '''
    # Want to solve for certain z value, so pull z coefficients
    az = coeffs[0][2]
    bz = coeffs[1][2]
    # Solving for when it's at the target_height
    cz = coeffs[2][2] - target_height

    determinant = bz**2 - 2 * az * cz

    # if the ball doesn't get launched high enough, may have no real solution
    if determinant >= 0:
        target_t = (-bz - np.sqrt(determinant)) / az
        if target_t <= 0:
            return None, None
        target_pos = coeffs[2] + coeffs[1] * target_t + 0.5 * coeffs[0] * target_t**2
        return target_pos, (target_t + t0)

    else:
        return None, None


# Calculate intrinsic camera matrices for both cameras
# Will be used to calculate the object rays from the camera
KXY = K_matrix(cameraXY_handle)
KXZ = K_matrix(cameraXZ_handle)


# main thread to constantly retrieve the current images, recalculate position, and plot
def main():
    # First must initialize all the plots and data that we want to update live

    # Initialize a list to store the ball positions over time for trajectory calculations
    ball_positions = []
    # Need times for trajectory calculations
    simulation_times = []

    # Lists for logging ball-to-basket error distance over the full run
    error_times = []
    error_distances = []

    # Only want the Franka to move once per launch
    has_moved = 0

    # dummy reference time so it doesn't reset before it starts
    ref_time = 100

    # two different cams for 3D location!
    imageXY = get_camera_image(sim, cameraXY_handle)
    imageXZ = get_camera_image(sim, cameraXZ_handle)

    # Threshold images for red
    pixel_positionsXY = func.threshold_RGB(imageXY, target_color=0, thresh=50)
    pixel_positionsXZ = func.threshold_RGB(imageXZ, target_color=0, thresh=50)

    # Calculate pixel centroids, make sure to return nothing if there is nothing
    centroidXY = (
        func.get_pixel_centroid(pixel_positionsXY) if pixel_positionsXY[0].size else None
    )
    centroidXZ = (
        func.get_pixel_centroid(pixel_positionsXZ) if pixel_positionsXZ[0].size else None
    )

    # Setup all the plotting stuff
    figure, axes = plt.subplots(1, 2)

    # This will display the images coming from each camera
    imageXY_artist = axes[0].imshow(imageXY)
    imageXZ_artist = axes[1].imshow(imageXZ)

    # This will display the centroid of the ball with a marker for each camera image
    centroidXY_artist, = axes[0].plot([], [], "x", color="yellow", markersize=12, markeredgewidth=2)
    centroidXZ_artist, = axes[1].plot([], [], "x", color="yellow", markersize=12, markeredgewidth=2)

    if centroidXY is not None:
        centroidXY_artist.set_data([centroidXY[0]], [centroidXY[1]])
    if centroidXZ is not None:
        centroidXZ_artist.set_data([centroidXZ[0]], [centroidXZ[1]])

    # Titles & axis off
    axes[0].set_title("Vision_sensorXY")
    axes[1].set_title("Vision_sensorXZ")
    for axis in axes:
        axis.axis("off")

    # live updates and monitoring for everything starts here
    try:
        while plt.fignum_exists(figure.number):
            sim_t = sim.getSimulationTime()

            # If the simulation was restarted or it's been sufficiently long enough, clear the data!
            if len(simulation_times) > 0:
                if (simulation_times[-1] > sim_t) or (sim_t - ref_time) >= wait_time:
                    ref_time = sim_t
                    has_moved = 0
                    simulation_times = []
                    ball_positions = []
                    target_position = None

            imageXY = get_camera_image(sim, cameraXY_handle)
            imageXZ = get_camera_image(sim, cameraXZ_handle)
            actual_position = sim.getObjectPosition(ball_handle, -1)

            # Log 3D Euclidean error distance between ball and basket tip while simulation is active
            if sim.getSimulationState() != sim.simulation_stopped:
                tip_pos = np.array(sim.getObjectPosition(tip_handle, sim.handle_world))
                dist = float(np.linalg.norm(np.array(actual_position) - tip_pos))
                error_times.append(sim_t)
                error_distances.append(dist)

            # Update the cam image
            imageXY_artist.set_data(imageXY)
            imageXZ_artist.set_data(imageXZ)

            # Re-threshold the images for red
            pixel_positionsXY = func.threshold_RGB(imageXY, target_color=0, thresh=25)
            pixel_positionsXZ = func.threshold_RGB(imageXZ, target_color=0, thresh=25)

            # If there is any red, calculate the centroid and update the plot
            if pixel_positionsXY[0].size:
                centroidXY = func.get_pixel_centroid(pixel_positionsXY)
                centroidXY_artist.set_data([centroidXY[0]], [centroidXY[1]])
            else:
                centroidXY_artist.set_data([], [])
                centroidXY = None
            if pixel_positionsXZ[0].size:
                centroidXZ = func.get_pixel_centroid(pixel_positionsXZ)
                centroidXZ_artist.set_data([centroidXZ[0]], [centroidXZ[1]])
            else:
                centroidXZ_artist.set_data([], [])
                centroidXZ = None

            # Check if the ball is in view, then calc position
            position_ball = None
            if centroidXY is not None and centroidXZ is not None:
                # Calculate rays coming from the camera origins through the detected centroids.
                dXY = linalg.inv(KXY) @ np.array([centroidXY[0], centroidXY[1], 1])
                dXZ = linalg.inv(KXZ) @ np.array([centroidXZ[0], centroidXZ[1], 1])

                # Rotate the rays to world frame
                dXY_world = R_XY @ dXY
                dXZ_world = R_XZ @ dXZ

                # Try to find the point of intersection of these two rays in the world frame
                position_ball = func.position_best_guess(
                    np.array(cameraXY_pos), dXY_world, np.array(cameraXZ_pos), dXZ_world
                )

                # Update the running data
                ball_positions.append(position_ball)
                simulation_times.append(sim_t)

            if len(ball_positions) >= 2:
                # Find parabolic paramaterization
                coeffs, t0 = trajectory_calc(ball_positions, simulation_times)

                # Find catch position, and slightly before for pose purposes
                target_position, target_t = guess_catchPosition(coeffs, catch_height, t0)
                target_position2, target_t2 = guess_catchPosition(coeffs, catch_height + .2, t0)

                if target_position is not None and target_position2 is not None and has_moved == 0:
                    # Set both dummys to the right positions
                    sim.setObjectPosition(dummy_handle, target_position.tolist(), -1)
                    sim.setObjectPosition(dummy_handle2, target_position2.tolist(), -1)

                    # Trigger the Franka to move, update has_moved so it doesn't move again
                    sim.setInt32Signal('move', 1)
                    has_moved = 1

                    # begin the timer until data reset for next launch
                    ref_time = sim_t

                    # print for testing
                    print(target_position, target_t)

            figure.canvas.draw_idle()
            plt.pause(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        plt.close(figure)
        if len(error_times) > 0:
            plt.figure(figsize=(8, 4.5))
            plt.plot(error_times, error_distances, linewidth=2, color='#1a73e8', label='3D Error Distance ||p_ball - p_tip||')
            plt.axhline(0.10, color='green', linestyle='--', linewidth=1.2, label='Catch Threshold (2r = 0.10 m)')
            plt.xlabel('Simulation Time (s)')
            plt.ylabel('Error Distance (m)')
            plt.title('Ball-to-Basket Position Error Over Time')
            plt.grid(True, alpha=0.3)
            plt.legend()
            plt.tight_layout()
            plt.savefig('error_distance.png', dpi=300)
            plt.show()


if __name__ == "__main__":
    main()