# Automated Colour-Based LEGO Sorting System Using the UR5 Robotic Arm (CoppeliaSim)

A UR5 with a suction cup picks LEGO bricks from a U-shaped conveyor, identifies their colour with a
vision sensor and sorts them into red, green and blue bins. Built in CoppeliaSim with a Lua controller.

![Cell layout](figures/cell_layout.png)

## Run it
1. Open `scene/LegoSorter_UR5_New.ttt` in CoppeliaSim.
2. Press **Start**. A panel shows bin counts, throughput and accuracy.
3. The console prints each brick's detected colour and cycle time, then a `DONE` summary.

When all 18 bricks are sorted, the script saves `lego_sort_log.csv` in the same folder as the scene. If that
folder cannot be written to, the log is skipped.

## Camera views
`controller/camera_views.lua` opens top, side and gripper views while the simulation runs. It hides the
ceiling lights, side fence and control cabinet during the run because they block the cameras, and puts them
back on **Stop**. It runs as a separate simulation script and does not change the sorter controller.

**Main view**

![Main view](figures/view_main.gif)

| Colour sensor | Top |
|---|---|
| ![Colour sensor view](figures/view_colour_sensor.gif) | ![Top view](figures/view_top.gif) |
| **Side** | **Gripper** |
| ![Side view](figures/view_side.gif) | ![Gripper view](figures/view_gripper.gif) |

*All five views show the same part of the run, at about 3× simulation speed.*

## Repository
| Folder | Contents |
|---|---|
| `scene/` | CoppeliaSim scene |
| `controller/` | Lua scripts: the sorter controller and the camera views (for reading; the scene runs its own copies) |
| `kinematics/` | DH model, forward and inverse kinematics, figure generator (Python, NumPy, Matplotlib) |
| `figures/` | Figures used in the report and slides |
| `docs/` | Presentation |

## How it works
Feed (18 bricks, 6 per colour) → see (centre 8×8 pixels of a 32×32 image) → pick (at x=0, y=−0.50 m)
→ place (sweep around the base to the matching bin). Motion uses `simIK` damped least squares.

## DH parameters (standard convention)
| Joint | θ (deg) | a (m) | α (deg) | d (m) |
|---|---|---|---|---|
| 1 | q1 | 0 | 90 | 0.089159 |
| 2 | q2 − 90 | −0.425 | 0 | 0 |
| 3 | q3 | −0.39225 | 0 | 0 |
| 4 | q4 − 90 | 0 | 90 | 0.10915 |
| 5 | q5 | 0 | −90 | 0.09465 |
| 6 | q6 | 0 | 0 | 0.0823 |

Row i gives the link matrix H from frame i−1 to frame i, H = Rot(z, θ) · Trans(z, d) · Trans(x, a) · Rot(x, α).
`kinematics/ur5_kinematics.py` uses the same standard DH convention.

`q` is the CoppeliaSim joint angle. Base frame at world z = 0.735 m, turned −90° about z; suction tip
0.0635 m beyond frame 6. The model matches the joint axes in the scene to within 1.7 mm over 500 random poses.

![DH frames](figures/dh_frames.png)

```bash
cd kinematics
pip install numpy matplotlib
python ur5_kinematics.py    # FK/IK for every pick and place target
python make_figures.py      # rebuild the figures
```

## Performance
One full run in CoppeliaSim: 18 bricks sorted in 213.0 s of simulation time (5.1 bricks/min), 6 in each bin,
with colour accuracy 18/18.

The times per bin below are calculated from the controller's motion timing.

| Bin | Pick to release (s) | Full cycle (s) |
|---|---|---|
| Red | 6.6 | 12.4 |
| Green | 5.4 | 10.0 |
| Blue | 5.2 | 9.6 |

![Joint angles](figures/joint_trajectory_red.png)

## Limitations
Bricks and conveyor are moved by script rather than physics, suction is an attach and release,
paths are not collision-checked and lighting is ideal.

## References
- [UR DH parameters](https://www.universal-robots.com/articles/ur/parameters-for-calculations-of-kinematics-and-dynamics/)
- [UR5 technical specification](https://www.universal-robots.com/media/1828033/ur5_tech_spec_web_en.pdf)
