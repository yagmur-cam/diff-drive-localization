"""
localization_sim.py: v3, main program
Drive a diff-drive robot with the arrow keys while an EKF estimates its pose.
The true robot (blue) moves with wheel-slip noise; the estimate (grey) uses
the commanded wheel speeds (predict) and noisy range measurements to
4 landmarks (update, every 10 frames). The circle shows the 3-sigma uncertainty.
"""

import numpy as np 
import pygame
import matplotlib.pyplot as plt 
from robot_model import step, kinematics
from drawing import draw_grid, draw_robot, draw_hud, to_screen
from ekf import predict, update 

# drives just like "teleop_robot.py"
# speeds are not fixed, they change with the keyboard 
# unlike "odeint", we compute one state per frame 
# no file, live variables instead

pygame.init()

# units are pixels 
size = width, height = 1200, 800
screen = pygame.display.set_mode(size) # the window 
clock = pygame.time.Clock()
color_trajectory = (255, 255, 153)
color_body = (100, 150, 255)
# start at screen center
# pose becomes one variable, instead of 3 gloabl variables (x, y, theta)
true_pose = (width/2, height/2, 0) # passed into every function that needs it

# adding noise to the true robot, because real wheels slip 
noise_std = 0.3 # wheel slip
sensor_std = 5 # sensor noise

# ---for EKF---
mu = np.array([width/2, height/2, 0.0]) # estimate only knows the commanded speeds
P = np.zeros((3, 3)) # we start knowing exactly where we are 
Q = np.diag([0.005, 0.005, 0.00005]) # wheel-slip uncertainty added per step (a tuning knob)
R = sensor_std**2 # R is the variance, so it's the std squared

u_L, u_R = 0, 0
r = 15 
s = 4*r # 60 
speed_step = 0.5 # how much one key press changes a speed
u_max = 10

landmarks = [(200, 600), (1000, 650), (300, 150), (950, 200)] # fixed points that the robot will see

# the loop (sense → think → act)---------------------------------------------------------------------------------------------------
running = True 
coordinates = []
font = pygame.font.SysFont("monospace", 20)
# the update runs 6 times a second (60 / 10), while predict still runs every frame
frame = 0
update_every = 10 # update only every 10 frame 

dr_pose = (width/2, height/2, 0) # the no-EKF robot 

# fill → append the point → draw trajectory → draw robot → flip 
times = []
err_dr = [] # dead reckoning
err_ekf = [] # with EKF 
t = 0
while running:
    # these need to run every frame, not once 
    # tick exactly once per frame, in step 1
    dt = clock.tick(60) / 1000 # returns the miliseconds since last frame
    frame += 1
    t += dt # each frame 
    times.append(t)
    # events (QUIT + KEYDOWN)
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False 
        # changing the left/right wheel speeds with the keyboard--teleop feature 
        # Like driving: ↑/↓ change both wheels (faster or slower), and ←/→ make one wheel faster and the other slower (turn)
        elif event.type == pygame.KEYDOWN: # KEYDOWN in the event loop fires once per press, so speed changes in steps 
            if event.key == pygame.K_UP: # faster forward
                u_L += speed_step
                u_R += speed_step
            elif event.key == pygame.K_DOWN: # slower, than backward 
                u_L -= speed_step 
                u_R -= speed_step
            # right wheel faster --> w > 0 → left turn
            elif event.key == pygame.K_LEFT: # turn left 
                u_L -= speed_step 
                u_R += speed_step
            elif event.key == pygame.K_RIGHT: # turn right 
                u_L += speed_step
                u_R -= speed_step
            elif event.key == pygame.K_SPACE: # stop 
                u_L = 0
                u_R = 0

    # clamp u_L, u_R (value, low, high)
    u_L = np.clip(u_L, -u_max, u_max)
    u_R = np.clip(u_R, -u_max, u_max)

    # adding noisy wheel speeds, proportional noise 
    noisy_u_L = u_L + np.random.normal(0, noise_std*np.abs(u_L)) # random noise, 60 times a second
    noisy_u_R = u_R + np.random.normal(0, noise_std*np.abs(u_R))

    # the next steps turn the new wheel speeds into motion 
    # kinematics + Euler step
    v, w = kinematics(u_L, u_R, r, s)
    true_pose = step(true_pose, noisy_u_L, noisy_u_R, r, s, dt)
    mu, P = predict(mu, P, u_L, u_R, r, s, dt, Q)
    dr_pose = step(dr_pose, u_L, u_R, r, s, dt) # with commanded speeds and no update 

    screen.fill((0, 0, 0)) # background color
    coordinates.append(to_screen(screen, true_pose, 0, 0)) # the robot's center (0, 0), converted to screen position
    if len(coordinates) > 2000:
        coordinates.pop(0) # remove the oldest point

    draw_grid(screen)
    if len(coordinates) > 1: # connects all the points in coordinates with smooth lines
        pygame.draw.aalines(screen, color_trajectory, False, coordinates)


    # Euler step becomes the predict step, and the landmark measurement becomes the update step
    measurements = []
    robot_screen = to_screen(screen, true_pose, 0, 0)
    for lx, ly in landmarks: # each landmark acts as a sensor
        pygame.draw.circle(screen, (255, 140, 0), (lx, height-ly), 8)
        true_dist = np.sqrt((true_pose[0]-lx)**2 + (true_pose[1]- ly)**2)
        measured_dist = true_dist + np.random.normal(0, sensor_std) # real sensors aren't perfect
        measurements.append(measured_dist)
        # the estimate will use these numbers to correct itself = EKF's update step 
        # start is the robot's center, end is (lx, height - ly)
        pygame.draw.line(screen, (90, 90, 90), robot_screen, (lx, height-ly), 1)

    # -----------EKF's update step----------
    if frame % update_every == 0:
        for z, lm in zip(measurements, landmarks):
            mu, P = update(mu, P, z, lm, R)
    
    draw_robot(screen, mu, u_L, u_R, r, s, (150, 150, 150))
    draw_robot(screen, true_pose, u_L, u_R, r, s, color_body)

    dr_error = np.sqrt((true_pose[0]-dr_pose[0])**2 + (true_pose[1]- dr_pose[1])**2) # the dead-reckoning error (true vs. dr_pose)
    err_dr.append(dr_error) 
    ekf_error = np.sqrt((true_pose[0]-mu[0])**2 + (true_pose[1]- mu[1])**2) # the EKF error (true vs. mu)
    err_ekf.append(ekf_error)

    radius = 3 * np.sqrt((P[0, 0] + P[1, 1]) / 2) # P[0, 0] = uncertainty in x, P[1, 1] = uncertainty in y (both in px²)
    robot2_screen = to_screen(screen, mu, 0, 0)
    pygame.draw.circle(screen, (211, 211, 211), robot2_screen, radius, 1)

    # HUD (heads-up display)
    error = np.sqrt((true_pose[0]-mu[0])**2 + (true_pose[1]- mu[1])**2)
    hud_lines = [f"v: {v:.1f} px/s", f"w: {w:.2f} rad/s", f"left wheel speed (u_L): {u_L:.1f} rad/s", 
                    f"right wheel speed (u_R): {u_R:.1f} rad/s", f"heading (theta): {np.degrees(true_pose[2]) % 360:.0f} deg",
                    f"position error: {error:.1f} px"]
    draw_hud(screen, font, hud_lines)
    pygame.display.flip()

pygame.quit()

plt.plot(times, err_dr, label='dead reckoning (no EKF)')
plt.plot(times, err_ekf, label='EKF', color='red')
plt.xlabel("time [s]")
plt.ylabel("position error [px]")
plt.title("Position error: dead reckoning vs. EKF")
plt.legend()
plt.savefig('error_plot.png', dpi=200)
plt.show()



