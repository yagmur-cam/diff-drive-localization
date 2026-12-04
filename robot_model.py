"""
robot_model.py: the robot's math (no pygame)
Diff-drive kinematics (wheel speeds -> v, w) and the Euler step
(pose -> next pose), in world coordinates.
Later reused as the EKF predict step.
"""

import numpy as np 

# the math: kinematics and the Euler step 
# the predict step that the EKF will use 
# can port to C++

def kinematics(u_L, u_R, r, s): # returns v, w
    v = r*(u_R+ u_L) / 2
    w = r*(u_R - u_L) / s
    return v, w 


# unpack pose, do the Euler step, return the new state (pose) as a tuple 
def step(pose, u_L, u_R, r, s, dt):  # the model works in world coordinates
    x, y, theta = pose
    v, w = kinematics(u_L, u_R, r, s)
    # Euler step 
    x += v*np.cos(theta)*dt
    y += v*np.sin(theta)*dt
    theta += w*dt
    return (x, y, theta)



