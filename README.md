# Automated Colour-Based LEGO Sorting System Using the UR5 Robotic Arm (CoppeliaSim)

A UR5 with a suction cup picks LEGO bricks from a U-shaped conveyor, identifies their colour with a
vision sensor and sorts them into red, green and blue bins. Built in CoppeliaSim (CoppeliaSim 2025) with a Lua controller.

> **Result:** 18 of 18 bricks sorted into the correct bin in 213.0 s of simulation time, or 5.1 bricks per minute.

![Main view](figures/view_main.gif)

## Team
**Group 10** KKMM4833 Manufacturing Automation, Universiti Kebangsaan Malaysia

## The sorting cell
The sorter is an example of flexible automation: a sensor decides what the robot does with each part.

![Cell layout](figures/cell_layout.png)

| Item | Setting |
|---|---|
| Bricks | 18 (6 per colour), in a fixed shuffled order |
| Conveyor speed, minimum brick spacing | 0.18 m/s, 0.11 m |
| Vision sensor | 32×32 pixel image, at x = −0.35 m |
| Pick point (x, y) | (0.00, −0.50) m, belt height 0.75 m |
| Bins (x, y) | Red (−0.30, 0.55), green (0.00, 0.55), blue (0.30, 0.55) m |
| Tool speed, travel height | 0.60 m/s, 0.95 m |

The controller repeats four steps:
1. **Feed:** a new brick enters once the previous one has moved on.
2. **See:** the centre 8×8 pixels of the image are classed as red, green or blue. A colour needs more than 20 of
   the 64 pixels.
3. **Pick:** when a classified brick reaches the pick point, the tool moves down and attaches it.
4. **Place:** the arm sweeps around its base to the matching bin, lowers, releases the brick and returns.

Each move follows s²(3 − 2s), so it starts and ends at zero speed. CoppeliaSim's `simIK` finds the joint angles with
damped least squares.

## Run it
1. Open `scene/LegoSorter_UR5_New.ttt` in CoppeliaSim.
2. Press **Start**. A panel shows bin counts, throughput and accuracy.
3. The console prints each brick's detected colour and cycle time, then a `DONE` summary.

![Status panel after 6 of 18 bricks](figures/status_panel.png)

*The panel after 6 of 18 bricks.*

When all 18 bricks are sorted, the script saves `lego_sort_log.csv` in the same folder as the scene. If that
folder cannot be written to, the log is skipped.

If the panel does not open and the console says `plugin simUI: init failed` with `mouseWheelZoomFactor`, close
CoppeliaSim, add the line `mouseWheelZoomFactor = 1.0` to `%appdata%\CoppeliaSim\usrset.txt` (Windows) and open it
again. The sorting works without the panel.

## Camera views
`controller/camera_views.lua` opens top, side and gripper views while the simulation runs. It hides the
ceiling lights, side fence and control cabinet during the run because they block the cameras, and puts them
back on **Stop**. It runs as a separate simulation script and does not change the sorter controller.

| Colour sensor | Top |
|---|---|
| ![Colour sensor view](figures/view_colour_sensor.gif) | ![Top view](figures/view_top.gif) |
| **Side** | **Gripper** |
| ![Side view](figures/view_side.gif) | ![Gripper view](figures/view_gripper.gif) |

*These four views and the main view at the top show the same part of the run, at about 3× simulation speed.*

## Kinematics

### DH parameters (standard convention)
| Joint | θ (deg) | a (m) | α (deg) | d (m) |
|---|---|---|---|---|
| 1 | q1 | 0 | 90 | 0.089159 |
| 2 | q2 − 90 | −0.425 | 0 | 0 |
| 3 | q3 | −0.39225 | 0 | 0 |
| 4 | q4 − 90 | 0 | 90 | 0.10915 |
| 5 | q5 | 0 | −90 | 0.09465 |
| 6 | q6 | 0 | 0 | 0.0823 |

The table follows the Denavit-Hartenberg method (UKM n.d.d). The values of a, α and d are the manufacturer's nominal
figures (Universal Robots 2018). `q` is the CoppeliaSim joint angle. The −90° offsets appear because the arm points straight up at the scene's zero
pose. The base frame is at world z = 0.735 m, turned −90° about z, and the suction tip is 0.0635 m beyond frame 6.

![DH frames](figures/dh_frames.png)

### Forward kinematics
Each row of the table gives one link matrix (UKM n.d.e), with C = cos and S = sin:

```math
H_{i-1}^{i} = \begin{bmatrix}
C\theta_i & -S\theta_i C\alpha_i & S\theta_i S\alpha_i & a_i C\theta_i \\
S\theta_i & C\theta_i C\alpha_i & -C\theta_i S\alpha_i & a_i S\theta_i \\
0 & S\alpha_i & C\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
```

Multiplying all six gives the flange relative to the base:

```math
H_0^6 = H_0^1 \, H_1^2 \, H_2^3 \, H_3^4 \, H_4^5 \, H_5^6
```

### Worked example: releasing a red brick
**Target:** suction tip at (−0.30, 0.55, 0.83) m in the world frame, pointing straight down. The world frame is
the fixed frame of the whole cell (UKM n.d.a).

**1. Move the target into the base frame.** Removing the base position and the tool length gives a 4×4
homogeneous matrix, which holds both rotation and position (UKM n.d.b):

```math
H_0^6 = \begin{bmatrix}
-0.4789 & 0.8779 & 0 & -0.5500 \\
0.8779 & 0.4789 & 0 & -0.3000 \\
0 & 0 & -1 & 0.1581 \\
0 & 0 & 0 & 1
\end{bmatrix}
```

**2. Solve the joints (inverse kinematics).** Here r with two subscripts is a rotation entry of the matrix above, P is
its last column, and P₅ = P − d₆·(third column) = (−0.5500, −0.3000, 0.2404) m is the origin of frame 5.

| Joint | Equation | Result |
|---|---|---|
| θ1 | atan2(P₅y, P₅x) ± acos(d₄ / √(P₅x² + P₅y²)) + 90° = −151.39° + 79.97° + 90° | 18.58° |
| θ5 | ± acos((Px·S1 − Py·C1 − d₄) / d₆) = ± acos(0) | −90.00° |
| θ6 | atan2((−r₁₂·S1 + r₂₂·C1) / S5, (r₁₁·S1 − r₂₁·C1) / S5) | −10.03° |
| θ3 | ± acos((x² + y² − a₂² − a₃²) / (2·a₂·a₃)) = acos(−0.1165) | 96.69° |
| θ2 | atan2(y, x) − atan2(a₃·S3, a₂ + a₃·C3) = 163.85° + 134.23° − 360° | −61.92° |
| θ4 | (θ2 + θ3 + θ4) − θ2 − θ3 = −90° + 61.92° − 96.69° | −124.77° |

(x, y) = (−0.5223, 0.1513) m is the origin of frame 4 seen from frame 1, found once θ1, θ5 and θ6 are known. The ± signs
give eight possible joint sets, because a serial arm often has more than one inverse solution (UKM n.d.c). The one used
here keeps the elbow up.

**3. Check with forward kinematics.** Putting these six angles back into the link matrices returns the tip to
(−0.300, 0.550, 0.830) m, which is the target.

`kinematics/ur5_kinematics.py` does the same for every pick and place target:

```bash
cd kinematics
pip install numpy matplotlib
python ur5_kinematics.py    # FK/IK for every pick and place target
python make_figures.py      # rebuild the figures
```

## Checks
| Check | Result |
|---|---|
| Inverse kinematics put back into forward kinematics, all 8 targets | Largest difference below 10⁻¹⁴ |
| DH model against the arm in the scene, 500 random poses | Tool position within 1.7 mm |
| Calculated run time against the simulation | 213 s calculated, 213.0 s measured |
| Farthest target against the UR5's reach | 0.63 m, reach 0.85 m (Universal Robots 2023) |
| Distance from singularities (Jacobian determinant, zero at a singularity) | Between 0.070 and 0.103 at the targets |
| Peak joint speed against the UR5's limit | 96°/s calculated, limit 180°/s (Universal Robots 2023) |

## Results
**Measured in CoppeliaSim** at a tool speed of 0.6 m/s:

| Bin | Bricks sorted | Correct | Pick to release (s) |
|---|---|---|---|
| Red | 6 | 6 | 6.6 |
| Green | 6 | 6 | 5.4 |
| Blue | 6 | 6 | 5.2 |
| **All** | **18** | **18 (100%)** | **213.0 s for the whole run** |

**Calculated** from the controller's motion timing, not measured:

| Bin | Turn of the arm from pick to bin | Full cycle with return (s) |
|---|---|---|
| Red | 209° | 12.4 |
| Green | 180° | 10.0 |
| Blue | 151° | 9.6 |

![Joint angles](figures/joint_trajectory_red.png)

*Calculated joint angles over one red-brick cycle.*

## Discussion
**Why red takes longest.** All three bins need the same up and down moves, so the difference comes from the sweep around
the base. Red needs the largest turn. The sweeps there and back take about 84 to 88% of each cycle, so moving the bins
closer to the pick point would save more time than speeding up the pick.

**What limits the output.** The first brick needs 21 s to reach the pick point. After that the arm is always busy and
bricks queue on the belt, so the arm sets the pace. A faster conveyor would only shorten the start.

**What happens at other tool speeds.** Only 0.6 m/s was run in the simulation. The other two rows are calculated.

| Tool speed (m/s) | Time for 18 bricks (s) | Bricks per minute | Peak joint speed (°/s, calculated) |
|---|---|---|---|
| 0.3 (calculated) | 405 | 2.7 | 48 |
| 0.6 (measured) | 213 | 5.1 | 96 |
| 1.2 (calculated) | 121 | 8.9 | 169 |

Doubling the speed from 0.6 to 1.2 m/s gives about 1.75 times the output, not twice. The 21 s wait does not change, and
the controller gives every move at least 0.25 s. At 1.2 m/s the arm is also close to its 180°/s joint limit.

**What the accuracy means.** All 18 colours were read correctly, but the bricks have clean colours and the lighting is
ideal. A real cell would have to deal with shadows, reflections and worn bricks. The simulation also places bricks at
programmed positions, so it cannot show placement error. The real UR5 has a repeatability of ±0.1 mm (Universal Robots 2023), to which the
conveyor, camera and gripper would add their own errors.

## Limitations
| Area | Limitation | Effect |
|---|---|---|
| Physics | A script moves the bricks and conveyor, and suction is an attach and release | Slipping, dropped bricks and weak suction never happen |
| Placement | A released brick is set straight into a fixed slot in its bin | Placement accuracy cannot be measured |
| Arm motion | Joints follow the inverse kinematics exactly, without motor torque or joint speed limits | A real UR5 would need these checked, above all at higher speeds |
| Collisions | Paths are not checked for collisions | A change to the layout could make the arm hit something unnoticed |
| Vision | Lighting is ideal, and only pure red, green and blue bricks are used | The 100% accuracy would probably be lower in a real cell |
| Unknown bricks | There is no reject bin, and a brick whose colour is not recognised waits at the pick point | One such brick would stop the line |
| Testing | One fixed brick order and one tool speed were run | Results for other orders and speeds are not measured |
| Safety | People, emergency stops and faults are not simulated | A real cell would need a risk assessment |

The most useful next steps are a reject bin for unknown bricks, collision-checked paths, and measured runs at other
speeds and brick orders.

## Repository
| Folder | Contents |
|---|---|
| `scene/` | CoppeliaSim scene |
| `controller/` | Lua scripts: the sorter controller and the camera views (for reading; the scene runs its own copies) |
| `kinematics/` | DH model, forward and inverse kinematics, figure generator (Python, NumPy, Matplotlib) |
| `figures/` | Figures and GIFs used here, in the report and in the slides |

## Declaration of AI assistance
Claude AI and ChatGPT were used as support tools for this assignment. They helped with research, explanations, coding
guidance, simulation troubleshooting and report writing. The student is responsible for checking the work and
understanding the information submitted.

## References
CoppeliaSim. 2025. Version 4.10. Zurich: Coppelia Robotics AG.

Universal Robots. 2018. DH parameters for calculations of kinematics and dynamics.
https://www.universal-robots.com/articles/ur/parameters-for-calculations-of-kinematics-and-dynamics/ [1 January 2027].

Universal Robots. 2023. UR5 technical details.
https://www.universal-robots.com/media/1828033/ur5_tech_spec_web_en.pdf [1 January 2027].

Universiti Kebangsaan Malaysia (UKM). n.d.a. Topic 5: Industrial robot fundamentals. KKMM4833 Manufacturing Automation. Slide.

Universiti Kebangsaan Malaysia (UKM). n.d.b. Topic 6: Robot arm position analysis. Part 2: Kinematic of robots: Position analysis. KKMM4833 Manufacturing Automation. Slide.

Universiti Kebangsaan Malaysia (UKM). n.d.c. Topic 7-1: Introduction to robot arm kinematics. KKMM4833 Manufacturing Automation. Slide.

Universiti Kebangsaan Malaysia (UKM). n.d.d. Topic 8-3: Denavit Hartenberg algorithms. KKMM4833 Manufacturing Automation. Slide.

Universiti Kebangsaan Malaysia (UKM). n.d.e. Topic 8-5: Example of robot kinematics. KKMM4833 Manufacturing Automation. Slide.
