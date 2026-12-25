# Strata Cobot: autonomous ore sorting and haulage in ROS 2

A UR7e robot arm and a mobile robot (eBot) sort and haul ore in simulation with no human in the loop. The arm finds ores with an RGB-D camera, picks each with a magnet and drops it in the container for its mineral. The mobile robot plans its own collision-free paths through a field of rocks and drives them.

All perception, inverse kinematics, motion planning and path planning is written from scratch, without MoveIt 2, Nav2 or any other ready-made planner.

Robotics course project, Amrita Vishwa Vidyapeetham, by **C Saihardhik Reddy**, **R Gagan Chowdary** and **K Charan Saatvikh Reddy**.

![Camera frame with the four detected ores](docs/images/detection.png)

## Results

Each trial used a freshly launched world with randomised ores or rocks.

| Subsystem | Result |
| --- | --- |
| Ore perception | Every ore located within 2–3 mm of its true position; correct up to 50% impurity, 74% of real held-out mineral photos (11% before) |
| Arm manipulation | 16 of 16 ores sorted into the correct container over four trials, no safety stops |
| Path planning | Paths as short as the reference shortest path (efficiency up to 1.00) |
| Path following | Within 0.09 m of every path, no collisions |
| Full mission | eBot hauls the ore package to the arm, the arm places it on the conveyor, the eBot drives home: about 2 min, one click |
| Re-planning | A rock the map does not have is seen by the lidar, and a new path is planned in 0.1 s |

## How it works

| Node | Role |
| --- | --- |
| `ore_perception.py` | Finds each ore by shape in the depth image, classifies its mineral by a vote over the colours of its whole face (real ores are rarely one colour), publishes tf2 frames |
| `arm_manipulation.py` | Damped least-squares IK with the tool vertical, collision-checked joint-space routes, straight vertical descents by resolved-rate control, force-confirmed magnet picks |
| `path_planning.py` | Clearance map from `/map`, A* on a 5 cm grid, shortcutting and corner tightening, clearance chosen so the path matches the shortest length |
| `path_following.py` | Pure-pursuit path following, turn to the final heading, stop on the pose; stops and reports anything the lidar sees on the path that the map does not have |
| `package_handoff.py` | The arm's side of the handoff: finds the ore package on the eBot, lifts it onto the conveyor intake, releases the eBot |

![System architecture](docs/images/architecture.png)

![Planned paths for the mobile robot](docs/images/paths.png)

The full write-up is the IEEE-format report, [`docs/Strata_Cobot_IEEE_Report.pdf`](docs/Strata_Cobot_IEEE_Report.pdf) (LaTeX source in [`report/`](report/)). The slides are [`docs/Strata_Cobot_Presentation.pptx`](docs/Strata_Cobot_Presentation.pptx).

## Impure ores

Real ores are rarely one clean colour: veins of other minerals, dark or brown matrix, dust and lighting all get in the way. The perception node therefore separates *where* an ore is (its height above the belt in the depth image) from *what* it is (the share of its face in each mineral's colour, with "uncertain" when no colour clearly wins).

![Accuracy against impurity](docs/images/impurity_robustness.png)

| Held-out real photos (Wikimedia Commons) | First detector | Colour vote |
| --- | --- | --- |
| Azurite | 10% | 50% |
| Malachite | 7% | 80% |
| Vanadinite | 17% | 93% |
| **All 90** | **11%** | **74%** |

The vote names the wrong mineral on 8% of these photos; the rest are left "uncertain". Azurite is the hardest: many real crystals look black, with blue only at the edges, so it needs just 1% of the face where the others need 3%. The cost is on ore with no mineral at all, where dark rock with a bluish tint can pass for azurite.

Reproduce with the scripts in [`experiments/`](experiments/). They need Python with OpenCV, NumPy and SciPy, not ROS 2:

```bash
python3 experiments/impurity_robustness.py     # painted impurities on a captured camera frame
python3 experiments/plot_impurity.py           # redraw docs/images/impurity_robustness.png from the CSV
python3 experiments/fetch_commons_photos.py    # 180 real photos + licence manifest
python3 experiments/calibrate_colour.py        # tune on 90 photos, test on the other 90
python3 experiments/real_mineral_photos.py     # first detector vs colour vote
```

## Full mission and re-planning

- **Full mission.** The arm is spawned into the mobile robot's world. The eBot collects the ore package and drives to the arm; the arm finds the package from the eBot's odometry, refined by the depth camera (4 mm), picks it with the magnet (2.94 N confirms the 0.30 kg package), lifts it clear of the deck and sets it on the conveyor intake; the eBot then drives home.
- **Re-planning.** Planned paths keep at least 0.30 m from every mapped rock, so a lidar return within 0.26 m of the path ahead is something the map does not have. The follower stops and reports it on `/ebot_obstacles`; the planner adds it to its map and re-plans from where the robot stands.

![Re-planning around a surprise rock](docs/images/dashboard_replan.jpg)

## Dashboard: one-click runs, live view

`dashboard/` is a small web app that runs ore sorting, the mobile robot lap or the full mission at the press of a button and mirrors it live: the arm camera with each detected ore outlined and its colour vote, what the arm is doing, the magnet force and the sorted count; or the arena map with the planned paths, the mobile robot's position and the lap's progress.

```bash
dashboard/run_dashboard.sh          # opens http://localhost:8765 in the browser
dashboard/install_launcher.sh       # once: adds "Strata Cobot" to the Ubuntu app menu
```

![Dashboard during ore sorting](docs/images/dashboard_sorting.jpg)

![Dashboard during the mobile robot lap](docs/images/dashboard_lap.jpg)

It needs only ROS 2 Jazzy and the simulation workspace (`~/ros2_ws`, or set `ROS2_WS`), and runs the nodes straight from `src/strata_cobot/scripts`, so no build is needed for it. Tick *Also open the Gazebo 3D window* to watch the simulator itself as well. During a lap, *Drop a surprise rock* places a rock on the robot's path that the map does not know about, to show it re-planning.

## Running it

Requirements: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, and the e-Yantra Strata Cobot simulation packages (`eyantra_kepler_colony`, `ur_description`, `ebot_description`) in `~/ros2_ws/src`.

1. Copy `src/strata_cobot` into `~/ros2_ws/src/` and build:

   ```bash
   cd ~/ros2_ws && colcon build --packages-select strata_cobot && source install/setup.bash
   ```

2. Ore sorting, in three terminals (start the nodes once the world reports it is ready):

   ```bash
   ros2 launch eyantra_kepler_colony task2a.launch.py
   ros2 run strata_cobot ore_perception.py
   ros2 run strata_cobot arm_manipulation.py
   ```

3. Mobile robot lap, in three terminals:

   ```bash
   ros2 launch eyantra_kepler_colony task2b.launch.py
   ros2 run strata_cobot path_planning.py
   ros2 run strata_cobot path_following.py
   ```

4. Full mission, in one terminal:

   ```bash
   ros2 launch strata_cobot full_mission.launch.py             # add gui:=true for the Gazebo window
   ```

   It goes through the same sequence as the dashboard's full mission button. Press Ctrl+C to close the simulation once it reports `Mission complete`. To run the sequence by hand instead, use five terminals and wait for each line before going on:

   ```bash
   ros2 launch eyantra_kepler_colony task2b.launch.py gui:=false rviz:=false   # wait for "world ready"
   ros2 launch ur_description spawn_ur7e.launch.py                             # wait for "ready: arm verified"
   ros2 run strata_cobot path_planning.py --ros-args -p handoff:=true
   ros2 run strata_cobot path_following.py
   ros2 run strata_cobot package_handoff.py                                    # over when the planner logs "Lap complete"
   ```

## Repository layout

```
src/strata_cobot/   ROS 2 package: the five nodes and the full-mission launch file
dashboard/          web dashboard: one-click runs and a live view of both robots
experiments/        perception experiments: impurities, real mineral photos, calibration
docs/               report PDF, slides (and the script that builds them), figures
report/             IEEE LaTeX source of the report (IEEEtran)
```

## Acknowledgement

The simulated world, robots and sensors are from the [e-Yantra](https://portal.e-yantra.org/) Strata Cobot environment, IIT Bombay.
