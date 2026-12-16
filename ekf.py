import numpy as np 
from robot_model import kinematics, step 

# matrix multiply @
# mu is thr best guess of pose (x, y, theta)
# P is a 3x3 matrix that says how unsure the guess is, if it's small it's confident
# q is how much uncertainty the wheel slip adds each step 
# F is how a smaller error in pose spreads through one step 
# H is the derivative with respect to the pose, linearized

def predict(mu, P, u_L, u_R, r, s, dt, Q):
    v, w = kinematics(u_L, u_R, r, s)
    mu_new = np.array(step(mu, u_L, u_R, r, s, dt))
    # F is how an error in the current pose spreads throught this step
    F = np.array([[1, 0, -v*np.sin(mu[2])*dt], [0, 1, v*np.cos(mu[2])*dt], [0, 0, 1]])
    P_new = F @ P @ F.T + Q
    return mu_new, P_new

def update(mu, P, z, landmark, R):
    lx, ly = landmark
    x, y, theta = mu 
    # the predicted distance from mu to landmark
    d = np.sqrt((lx-x)**2 + (ly-y)**2) 
    # innovation
    innovation = z-d
    H = np.array([[-(lx-x)/d, -(ly-y)/d, 0]]) # 1x3 row matrix
    # how much to trust it, 1x1 matrix
    S = H @ P @ H.T + R # R is the sensor noise 
    # Kalman gain
    K = P @ H.T / S # 3x1 column 
    mu = mu + (K*innovation).flatten() # make the 3x1 column into a flat list of 3 
    P = (np.eye(3) - K @ H) @ P # np.eye(3) is the 3×3 identity matrix I
    return mu, P