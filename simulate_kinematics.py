"""
simulate_kinematics.py: v1, offline simulation
Solves the diff-drive forward kinematics with odeint for fixed wheel speeds
and saves the trajectory (x, y, theta) to simData.npy.
Run this before animate_robot.py.
"""

# solve the differential drive mobile robot forward kinematics problem

import numpy as np 
import matplotlib.pyplot as plt 
from scipy.integrate import odeint # turns derivatives into positions

# robot parameters, units are pixels
r = 15 # wheel radius 
s = 4*r # the distance between wheel centers 

timeVector = np.linspace(0, 100, 10000) # start at 0, end at 100 and have 10000 steps in between 

# robot control variables (left/right wheel velocities)
dphiLA = 2*np.ones(timeVector.shape)
dphiRA = 1.4*np.ones(timeVector.shape)

# define a system of differential equations
# x[0] = x, x[1] = y, x[2] = theta 
# timePoints is the vector of simulation time 
# doesn't compute positions, answers "if the robot is at state x at time t, how fast is each part of the state changing?"
def differentialModel(x, t, timePoints, sC, rC, dhpiLArray, dphiRArray):
    # look up the wheel speeds at time t 
    # interp, unlike odeint estimates the wheel speeds at that exact time, not in between time points
    dphiLt = np.interp(t, timePoints, dhpiLArray) 
    dphiRt = np.interp(t, timePoints, dphiRArray) 

    dxdt = 0.5*rC*dphiLt*np.cos(x[2]) + 0.5*rC*dphiRt*np.cos(x[2])
    dydt = 0.5*rC*dphiLt*np.sin(x[2]) + 0.5*rC*dphiRt*np.sin(x[2])
    # if the right wheel is faster, the robot turns left
    dthetadt = (rC/sC)*dphiRt - (rC/sC)*dphiLt # theta increases counter-clockwise, turning left 

    # right side of the state equation
    dxstate=[dxdt, dydt, dthetadt]
    return dxstate

# define the initial values for the simulation 
# x, y, theta 
initialState = np.array([500, 400, 0])
# solve the forward kinematics problem 
# has 10,000 rows and 3 columns, [x, y, phi] at each time 
solutionArray = odeint(differentialModel, initialState,
                       timeVector, args=(timeVector, s, r, dphiLA, dphiRA))

#save the simulation data 
np.save('simData.npy', solutionArray) # save the matrix, to later visualize 

# plot the results 
plt.plot(timeVector, solutionArray[:, 0], 'b', label='x')
plt.plot(timeVector, solutionArray[:, 1], 'r', label='y')
plt.plot(timeVector, solutionArray[:, 2], 'm', label='theta')
plt.xlabel('time')
plt.ylabel('x, y, theta')
plt.legend()
plt.savefig('simResults.png', dpi=600)
plt.show()
