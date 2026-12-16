"""
animate_robot.py: v1, offline playback
Loads simData.npy and replays the precomputed trajectory in pygame.
No physics here, drawing only.
"""

import pygame
import numpy as np 

pygame.init()

# units are pixels 
size = width, height = 1200, 800
screen = pygame.display.set_mode(size)
clock = pygame.time.Clock()
body_radius = 30 
heading_length = 45 
wheel_radius = 8 
wheel_offset = 30 # s/2 from the simulation
color_body = (100, 150, 255)
color_heading = (255, 80, 80)
color_wheels = (200, 200, 200)
color_trajectory = (255, 255, 153)

i = 0 # frame counter
# load the simulation data that we got by solving the forward kinematics problem 
solutionArray = np.load('simData.npy')
x = solutionArray[:, 0] # x coordinate of the center of the robot 
y = solutionArray[:, 1] # y coordinate of the center of the robot
screen_y = height - y # pygame has y pointing down, so convert 
theta = solutionArray[:, 2]

# the robot trajectory 
running = True 
coordinates = []
# fill → append the point → draw trajectory → draw robot → flip → tick → i += 1
while (running and i<len(x)):
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False 

    # background color
    screen.fill((0, 0, 0))

    coordinates.append((x[i], screen_y[i]))


    # draw the trajectory-------------------------------------------------------------------------------------
    if i > 1: # if we have more than 1 point 
        pygame.draw.lines(screen, color_trajectory, False, coordinates, 6)

    # draw the robot from its pose------------------------------------------------------------------------------
    # body 
    # center = (x[i], screen_y[i])
    # surface, color, center, radius
    pygame.draw.circle(screen, color_body, (x[i], screen_y[i]), body_radius)

    # heading 
    # frames: columns are axes 
    # starts and center and ends at center+L in the heading direction
    # surface, color, start, end, width
    pygame.draw.line(screen, color_heading, (x[i], screen_y[i]), 
                     (x[i]+heading_length*np.cos(theta[i]), screen_y[i]-heading_length*np.sin(theta[i])), 4)

    # wheels 
    # "left of the robot" is the direction (−sin θ, cos θ)
    pygame.draw.circle(screen, color_wheels, # left wheel 
                       (x[i]-wheel_offset*np.sin(theta[i]),  screen_y[i]-wheel_offset*np.cos(theta[i])), wheel_radius) 
    pygame.draw.circle(screen, color_wheels, 
                       (x[i]+wheel_offset*np.sin(theta[i]),  screen_y[i]+wheel_offset*np.cos(theta[i])), wheel_radius) # right wheel 

    # part of event loop 
    pygame.display.flip()
    # introduce a delay 
    pygame.time.delay(1)
    clock.tick(100)
    i += 1

pygame.quit()
