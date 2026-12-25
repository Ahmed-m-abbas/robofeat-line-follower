# Line follower robot: three brains, one track

The complete code from the RoboFeat video **"Build a Line Follower Robot and Make It FAST | Webots Python Tutorial"**.
One Python file builds a table, a line and a small robot in the free simulator Webots, and drives it. You choose the brain.

## What you need
- Python 3 (tested with 3.13.3). On Windows, tick "Add python.exe to PATH".
- [Webots R2027a](https://cyberbotics.com). Tested on Windows.

## Run it
1. In Webots, make a new project with a new world. No background picture and no light are needed.
2. In the scene tree, set `WorldInfo` > `basicTimeStep` to `5`.
3. Click `Background`, press +, and add `Base nodes` > `Robot`. It is empty: the code builds its body.
4. Set its `supervisor` to `TRUE`.
5. Put `line_racer.py` in `controllers/line_racer/` inside your project.
6. Set the Robot's `controller` to `line_racer`.
7. Save the world, press Reset, then Run.

You should see `simple lap 1: 10.24 seconds`.

## Try this
Change the numbers at the top of the file:
| Setting | Best lap |
|---|---|
| `BRAIN = "simple"`, `SPEED = 2.0` | 10.24 s |
| `BRAIN = "smooth"`, `SPEED = 2.0` | 5.64 s |
| `BRAIN = "racer"`, `SPEED = 3.4`, `GRIP = 7.0` | 4.94 s |
| the same with `GRIP = 8.0` | 4.77 s |
| the same with `GRIP = 9.0` | 4.66 s |
| the same with `GRIP = 10.0` | falls in lap 3 |

These are for `SEED = 5`. In 20 starts, GRIP 7 and 8 never crashed, 9 crashed once, 10 five times.

Then move the points in `LINE` and draw your own track. Keep x between -2.2 and 2.2, and y between -0.9 and 0.9.

## Credits
Simulator: Webots by Cyberbotics (Apache 2.0). Not made, sponsored or endorsed by Cyberbotics.
