#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Sun Oct 22 18:16:47 2023

@author: zxc703
"""

from http import client

import coppeliasim_zmqremoteapi_client as zmq
import matplotlib.pyplot as plt
import numpy as np
import copy
import scipy.optimize as opt

'''------------------ COMPLETE THE FUNCTIONS BELOW    --------------------------'''

def threshold(image_array,thresh=25):
    '''
    PART 1 QUESTION 1(a)
    Apply a threshold to a grayscale image array to identify pixel positions exceeding a specified threshold.

    Args:
    image_array (numpy.ndarray): A 2D NumPy array representing an image with pixel values to be thresholded.
    thresh (int, optional): The threshold value above which pixel positions are identified.

    Returns:
    tuple: A tuple containing two NumPy arrays. The first array represents the y-positions (rows) of pixels exceeding the threshold,
        and the second array represents the x-positions (columns) of pixels exceeding the threshold.
    
    '''   
    # hint the np.where function can be useful
    
    #returns tuple of two arrays, first is y positions, second is x positions
    pixel_positions = np.where(image_array > thresh)
    
    return pixel_positions


def get_pixel_centroid(pixel_positions):
    '''
    PART 1 QUESTION 1(b)
    Calculate the centroid (center of mass) of a set of pixels in an image based on their positions.

    Args:
        pixel_positions (numpy.ndarray): A 2 element list with numpy vectors of length N representing the positions of pixels in an image.
        The first element contains the y-positions (rows) of the pixels, and the second row contains the x-positions (columns) of the pixels.

    Returns:
    numpy.ndarray: A 1D NumPy array of shape (2,) representing the centroid coordinates of the pixel positions.
        The first element of the array (centroid[0]) corresponds to the x-coordinate (u-bar),
        and the second element (centroid[1]) corresponds to the y-coordinate (v-bar) of the centroid.'''
    
    #since we have already picked out the thresholded pixels, just need the averages
    v_bar = np.mean(pixel_positions[0]) #rows/y
    u_bar = np.mean(pixel_positions[1]) #cols/x 
    
    return np.array((u_bar,v_bar))


def compute_pos_from_pix(pixel_uv,resolution,focal_length,pixels_per_inch,z_distance):
    '''
    PART 1 QUESTION 1(c)
    Calculate the real-world position coordinates from pixel coordinates in a camera image.
    
    Args:
        pixel_uv (tuple): A tuple representing the pixel coordinates (u, v) in the camera image.
        resolution (int): The resolution of the camera image, typically measured in pixels.
        focal_length (float): The focal length of the camera lens in meters.
        pixels_per_inch (float): The number of pixels per inch of the camera sensor.
        z_distance (float): The distance of the object from the camera along the optical axis, in meters.
    
    Returns:
        numpy.ndarray: A 1D NumPy array of shape (3,) representing the real-world position coordinates (x, y, z) of the object.
    
    '''
    
    origin = resolution/2
    #distance from center in pixels, divide by pixels per inch, times f divided by z in meters
    x_pos = (pixel_uv[0]-origin) * z_distance / (focal_length * pixels_per_inch * 39.3701) 
    y_pos = (pixel_uv[1]-origin) * z_distance / (focal_length * pixels_per_inch * 39.3701) 
    #these are in meters 
    return np.array((x_pos,y_pos,z_distance))

def threshold_RGB(image_array, target_color, thresh=25, color_margin=40):
    '''
    PART 2 QUESTION 1
    Apply a threshold to an RGB image array to identify pixel positions exceeding a specified threshold in a specific color channel.

    Args:
        image_array (numpy.ndarray): A 3D NumPy array representing an RGB image with pixel values to be thresholded.
        target_color (int): An integer representing the color channel (0 for red, 1 for green, 2 for blue) to be thresholded.
        thresh (int, optional): The threshold value above which pixel positions are identified.
        color_margin (int, optional): The minimum amount by which the target channel must exceed both other channels.

    Returns:
        tuple: A tuple containing two NumPy arrays. The first array represents the y-positions (rows) of pixels exceeding the threshold in the specified color channel,
            and the second array represents the x-positions (columns) of pixels exceeding the threshold in the specified color channel.
    
    '''
    target_array = image_array[:, :, target_color].astype(np.int16)
    
    other_channels = [channel for channel in range(3) if channel != target_color]
    color_mask = (
        (target_array > thresh)
        & (target_array - image_array[:, :, other_channels[0]].astype(np.int16) >= color_margin)
        & (target_array - image_array[:, :, other_channels[1]].astype(np.int16) >= color_margin)
    )
    pixel_positions = np.where(color_mask)
    
    return pixel_positions

#New functions

def K_matrix(cam_handle, focal_length, pixels_per_inch):
    '''
    given the camera handle, will return the K matrix for that camera
    Using the focal lengths and resolution. 
    End goal is to construct a ray from the origin of the camera to the object.
    '''
    client = zmq.RemoteAPIClient()
    sim = client.getObject('sim')
    
    #get both resolution params
    W = sim.getObjectInt32Param(cam_handle, sim.visionintparam_resolution_x)
    H = sim.getObjectInt32Param(cam_handle, sim.visionintparam_resolution_y)

    fx = focal_length * pixels_per_inch * 39.3701
    fy = focal_length * pixels_per_inch * 39.3701
    cx = (W-1)/2
    cy = (H-1)/2
    
    K = np.array([[fx, 0, cx],
                  [0, fy, cy],
                  [0, 0, 1]])  
    return K 

def position_best_guess(cam1_origin, ray1_direction, cam2_origin, ray2_direction):
    '''
    The two rays due to noise may not actually intersect
    given two rays, will return the best guess of the intersection point of the two rays
    '''
    # Normalize the direction vectors
    d1 = ray1_direction / np.linalg.norm(ray1_direction)
    d2 = ray2_direction / np.linalg.norm(ray2_direction)

    # Calculate the cross product of the direction vectors
    cross_d1_d2 = np.cross(d1, d2)
    norm = np.linalg.norm(cross_d1_d2) ** 2

    # If the rays are parallel (denom is close to zero), return None
    if norm < 1e-6:
        return None

    def distance_function(t,s):
        point_ray1 = cam1_origin + t * d1
        point_ray2 = cam2_origin + s * d2
        return np.linalg.norm(point_ray1 - point_ray2)

    # Optimize this distance function to find closest point of intersection
    result = opt.minimize(distance_function, [0, 0], method='BFGS')
    t, s = result.x

    # Calculate the closest points on each ray
    closest_point_ray1 = cam1_origin + t * d1
    closest_point_ray2 = cam2_origin + s * d2

    # Return the midpoint between the closest points as the best guess for intersection
    best_guess_position = (closest_point_ray1 + closest_point_ray2) / 2
    return best_guess_position
    
    