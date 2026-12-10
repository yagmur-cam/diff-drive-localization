"""
teleop_robot.py: v2, interactive single-file version
Drive the robot with the arrow keys. Integrates the kinematics live
(Euler step per frame) and draws the robot, grid, wheel arrows and HUD.
"""

import numpy as np 
import pygame

# speeds are not fixed, they change with the keyboard 
# unlike "odeint", we computeg one state per frame 
# no file, live variables instead

pygame.init()

# units are pixels 
size = width, height = 1200, 800
screen = pygame.display.set_mode(size) # the window 
clock = pygame.time.Clock()
heading_length = 45 
color_body = (100, 150, 255)
color_heading = (255, 80, 80)
color_wheels = (200, 200, 200)
color_trajectory = (255, 255, 153)
# the state [x, y, theta]
# start at screen center
x = width / 2
y = height / 2
theta = 0 # heading 
u_L, u_R = 0, 0
r = 15 
s = 4*r # 60 
step = 0.5 # how much one key press changes a speed
u_max = 10

# the loop (sense → think → act)---------------------------------------------------------------------------------------------------
running = True 
coordinates = []
font = pygame.font.SysFont("monospace", 20)


def draw_wheel_arrows(wx, wy, u):
    # unequal arrows mean a turn
    # "forward" is (cos θ, −sin θ), the - is the y flip
    # when u is negative, length is negative, so the arrow automatically points backward
    arrow_scale = 3
    length = arrow_scale*r*u
    end_x = wx + length*np.cos(theta)
    end_y = wy - length*np.sin(theta)
    if u >= 0: # color by sign 
        color = (80, 220, 120)
    else:
        color = (255, 150, 50)
    pygame.draw.line(screen, color, (wx, wy), (end_x, end_y), 4)


# converts one point and returns one screen position
# "take this point on the robot, and tell me where it is on screen"
def to_screen(px, py, x, y, theta): # rotate, translate, flip y 
    x_w = x + px*np.cos(theta) - py*np.sin(theta)
    y_w = y + px*np.sin(theta) + py*np.cos(theta)
    screen_x, screen_y = x_w, height - y_w
    return (screen_x, screen_y)


def draw_rect(cx, cy, length, width, color):
    # cx, cy: rectangle center, in the ROBOT frame
    # FL, FR, BR, BL
    corners = [(cx + length/2, cy + width/2),
        (cx + length/2, cy - width/2),
        (cx - length/2, cy - width/2),
        (cx - length/2, cy + width/2),]
    points = []
    # px, py = the corner (robot frame), and x, y, theta = the robot's pose
    for px, py in corners:
        points.append(to_screen(px, py, x, y, theta)) # convert 
    pygame.draw.polygon(screen, color, points)


# fill → append the point → draw trajectory → draw robot → flip 
while running:
    # these need to run every frame, not once 
    # tick exactly once per frame, in step 1
    dt = clock.tick(60) / 1000 # returns the miliseconds since last frame
    # events (QUIT + KEYDOWN)
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False 
        # changing the left/right wheel speeds with the keyboard--teleop feature 
        # Like driving: ↑/↓ change both wheels (faster or slower), and ←/→ make one wheel faster and the other slower (turn)
        elif event.type == pygame.KEYDOWN: # KEYDOWN in the event loop fires once per press, so speed changes in steps 
            if event.key == pygame.K_UP: # faster forward
                u_L += step
                u_R += step
            elif event.key == pygame.K_DOWN: # slower, than backward 
                u_L -= step 
                u_R -= step
            # right wheel faster --> w > 0 → left turn
            elif event.key == pygame.K_LEFT: # turn left 
                u_L -= step 
                u_R += step
            elif event.key == pygame.K_RIGHT: # turn right 
                u_L += step
                u_R -= step
            elif event.key == pygame.K_SPACE: # stop 
                u_L = 0
                u_R = 0

    # clamp u_L, u_R (value, low, high)
    u_L = np.clip(u_L, -u_max, u_max)
    u_R = np.clip(u_R, -u_max, u_max)

    # the next steps turn the new wheel speeds into motion 
    # kinematics------------------------------------------------------------------------------------------------------------------
    v = r*(u_R+ u_L) / 2
    w = r*(u_R - u_L) / s

    # Euler step -----------------------------------------------------------------------------------------------------------------
    x += v*np.cos(theta)*dt
    y += v*np.sin(theta)*dt
    screen_y = height - y # with the new y 
    theta += w*dt

    screen.fill((0, 0, 0)) # background color
    coordinates.append((x, screen_y))
    if len(coordinates) > 2000:
        coordinates.pop(0) # remove the oldest point

    # background grid
    # vertical lines
    for gx in range(0, width, 100): # every 100 px
        pygame.draw.line(screen, (40, 40, 40), (gx, 0), (gx, height))
    # horizontal lines
    for gy in range(0, height, 100):
        pygame.draw.line(screen, (40, 40, 40), (0, gy), (width, gy))

    #draw: fill, trajectory, body, heading, wheels----------------------------------------------------------------------------------
    if len(coordinates) > 1: 
        pygame.draw.aalines(screen, color_trajectory, False, coordinates)

    # draw the body 
    draw_rect(0, 0, 70, 50, color_body)

    # heading 
    # frames: columns are axes 
    # starts and center and ends at center+L in the heading direction
    # heading line: start = robot-frame (0, 0), end = (heading_length, 0)
    start = to_screen(0, 0, x, y, theta) # start at robot's center
    end = to_screen(heading_length, 0, x, y, theta) # end 45 px straight ahead of the center
    pygame.draw.line(screen, color_heading, start, end, 4)

    # wheels 
    # # wheels: robot-frame rectangles at (0, ±s/2)
    # in the robot frame, the wheels sit at (0, +s/2) (left) and (0, −s/2) (right): on the robot's sideways axis, half the wheelbase out
    left_x, left_y = to_screen(0, s/2, x, y, theta)
    right_x, right_y = to_screen(0, -s/2, x, y, theta)
    draw_rect(0, s/2, 24, 10, color_wheels) # left wheel
    draw_rect(0, -s/2, 24, 10, color_wheels) # right wheel 
    #left_x, left_y = x-wheel_offset*np.sin(theta),  screen_y-wheel_offset*np.cos(theta)
    #right_x, right_y = x+wheel_offset*np.sin(theta),  screen_y+wheel_offset*np.cos(theta)
    draw_wheel_arrows(left_x, left_y, u_L)
    draw_wheel_arrows(right_x, right_y, u_R)

    # HUD (heads-up display)
    hud_lines = [f"v: {v:.1f} px/s", f"w: {w:.2f} rad/s", f"left wheel speed (u_L): {u_L:.1f} rad/s", 
                    f"right wheel speed (u_R): {u_R:.1f} rad/s", f"heading (theta): {np.degrees(theta) % 360:.0f} deg"]
    for i, line in enumerate(hud_lines):
        text_y = 10 + 25*i # one render per line, moving y down about 25 px each time
        text_img = font.render(line, True, (255, 255, 255)) # turns a str into an img
        screen.blit(text_img, (10, text_y)) 
    pygame.display.flip()

pygame.quit()


