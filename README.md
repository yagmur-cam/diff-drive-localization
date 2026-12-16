# diff-drive-localization

One sentence: what it is.
[GIF of it driving]

## What it does
3 bullets: teleop robot · wheel-slip drift · EKF corrects it with landmarks

## Run it
pip install -r requirements.txt
python localization_sim.py
Controls: ↑↓ speed, ←→ turn, space stop

## How it works
- Kinematics: v and ω from wheel speeds (2 formulas)
- Drift: noisy wheels make dead reckoning wander
- EKF: predict with the wheels, update with distances to landmarks

## Results
[error plot] + one sentence on what it shows

## Files
Small table: file → one line each

## Credits / next steps
Started from [this YouTube tutorial](https://www.youtube.com/watch?v=fx6bxPJ6BEs); extended. 1–2 ideas for later.