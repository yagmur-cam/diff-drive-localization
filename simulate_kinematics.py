# solve the differential drive mobile robot forward kinematics problem

import numpy as np 
import matplotlib.pyplot as plt 
from scipy.integrate import odeint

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
def differentialModel(x, t, timePoints, sC, rC, dhpiLArray, dphiRArray):
    dphiLt = np.interp(t, timePoints, dhpiLArray) # value of dphL at time t 
    dphiRt = np.interp(t, timePoints, dphiRArray) # value of dphiR at time t 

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
