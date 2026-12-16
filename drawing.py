"""
drawing.py: everything that draws (no physics)
Robot-frame -> screen transform, robot shapes, wheel arrows,
grid and HUD. Every function takes the screen and the pose it draws.
"""

import pygame 
import numpy as np 

heading_length = 45 
color_body = (100, 150, 255)
color_heading = (255, 80, 80)
color_wheels = (200, 200, 200)

# only for points on the robot (robot frame)
# converts one point and returns one screen position
# "take this point on the robot, and tell me where it is on screen"
def to_screen(screen, pose, px, py): # rotate, translate, flip y 
    x,y, theta = pose
    height = screen.get_height() # can get the height from screen 
    x_w = x + px*np.cos(theta) - py*np.sin(theta)
    y_w = y + px*np.sin(theta) + py*np.cos(theta)
    screen_x, screen_y = x_w, height - y_w
    return (screen_x, screen_y)


def draw_rect(screen, pose, cx, cy, length, width, color):
    # cx, cy: rectangle center, in the ROBOT frame
    # FL, FR, BR, BL
    corners = [(cx + length/2, cy + width/2),
        (cx + length/2, cy - width/2),
        (cx - length/2, cy - width/2),
        (cx - length/2, cy + width/2),]
    points = []
    # px, py = the corner (robot frame), and x, y, theta = the robot's pose
    for px, py in corners:
        points.append(to_screen(screen, pose, px, py)) # convert 
    pygame.draw.polygon(screen, color, points)


def draw_wheel_arrows(screen, pose, wx, wy, u, r):
    x, y, theta = pose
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


def draw_grid(screen):
    width = screen.get_width()
    height = screen.get_height()
    # background grid
    # vertical lines
    for gx in range(0, width, 100): # every 100 px
        pygame.draw.line(screen, (40, 40, 40), (gx, 0), (gx, height))
    # horizontal lines
    for gy in range(0, height, 100):
        pygame.draw.line(screen, (40, 40, 40), (0, gy), (width, gy))


def draw_hud(screen, font, lines):
    # HUD (heads-up display)
    for i, line in enumerate(lines): # main loop build the list and this function draws it
        text_y = 10 + 25*i # one render per line, moving y down about 25 px each time
        text_img = font.render(line, True, (255, 255, 255)) # turns a str into an img
        screen.blit(text_img, (10, text_y)) 


# draws the body, wheels, heading and arrows by calling the functions above 
# later will be called once per robot 
def draw_robot(screen, pose, u_L, u_R, r, s, color):
    # draw the body, centered at (0, 0), 70 long, 50 wide
    draw_rect(screen, pose, 0, 0, 70, 50, color)

    # heading 
    # frames: columns are axes 
    # starts and center and ends at center+L in the heading direction
    # heading line: start = robot-frame (0, 0), end = (heading_length, 0)
    start = to_screen(screen, pose, 0, 0) # start at robot's center
    end = to_screen(screen, pose, heading_length, 0) # end 45 px straight ahead of the center
    pygame.draw.line(screen, color_heading, start, end, 4)

    # wheels 
    # # wheels: robot-frame rectangles at (0, ±s/2)
    # in the robot frame, the wheels sit at (0, +s/2) (left) and (0, −s/2) (right): on the robot's sideways axis, half the wheelbase out
    left_x, left_y = to_screen(screen, pose, 0, s/2) # left wheel center
    right_x, right_y = to_screen(screen, pose, 0, -s/2) # right wheel center
    # wheel center in the robot frame 0, s/2 and 0, -s/2
    draw_rect(screen, pose, 0, s/2, 24, 10, color_wheels) # left wheel
    draw_rect(screen, pose, 0, -s/2, 24, 10, color_wheels) # right wheel 
    # in screen coordinates
    draw_wheel_arrows(screen, pose, left_x, left_y, u_L, r)
    draw_wheel_arrows(screen, pose, right_x, right_y, u_R, r)







