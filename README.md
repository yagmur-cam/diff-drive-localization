# diff-drive-localization

A differential-drive robot simulation in Python: you drive the robot with the keyboard while an Extended Kalman Filter tracks its position using landmark distances.

<img src="demo1.gif" width="600">

## What it does
- **Teleop:** drive a differential-drive robot with the arrow keys
- **Drift:** the true robot's wheels slip, so dead reckoning slowly loses track of where it is
- **Localization:** an EKF fuses wheel odometry with noisy distances to landmarks and keeps the error small


## Run it

```bash
pip install -r requirements.txt
python localization_sim.py
```
Controls:
- ↑ / ↓: faster / slower
- ← / →: turn left / right
- Space: stop


## How it works

(r = wheel radius and s = distance between the wheels)

- **Kinematics:** wheel speeds $\dot\varphi_L, \dot\varphi_R$ give the robot's forward and turning speed:
  $v = \frac{r}{2}(\dot\varphi_R + \dot\varphi_L)$, $\omega = \frac{r}{s}(\dot\varphi_R - \dot\varphi_L)$.
  The pose $(x, y, \theta)$ is updated every frame with an Euler step.
- **Drift:** the true robot's wheels slip (random noise), so a robot that only counts wheel turns (dead reckoning) slowly wanders off.
- **EKF:** *predict* moves the estimate with the commanded wheel speeds and grows its uncertainty; *update* corrects it with noisy distances to 4 landmarks (6 times a second).


## Results

<img src="error_plot.png" width="500">

Without correction, the dead-reckoning error grows to ~45 px in 80 s; the EKF keeps it under ~6 px.

## Files
| File | What it does |
|---|---|
| `localization_sim.py` | Main program: teleop + noisy robot + EKF + error plot |
| `robot_model.py` | Kinematics and Euler step (pure math, no pygame) |
| `ekf.py` | EKF predict and update |
| `drawing.py` | Robot, grid, HUD and robot-frame → screen transform |
| `teleop_robot.py` | Earlier single-file teleop version |
| `simulate_kinematics.py` → `animate_robot.py` | Original offline version: solve with `odeint`, then replay |


## Credits / next steps
The kinematics simulation started from [this YouTube tutorial](https://www.youtube.com/watch?v=fx6bxPJ6BEs); fixed and extended with live teleop, noise, landmarks and the EKF.

Next:
- Landmarks visible only within a limited sensor range
- Bearing measurements (angle to landmark) to also correct the heading
- Port the EKF to C++ for a microcontroller
- Simulated 2D LiDAR (range sweep) as the sensor, linked to a possible LiDAR project