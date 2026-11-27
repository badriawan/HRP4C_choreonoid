# HRP-4C in Choreonoid

This project plays back a synchronized motion reference for the HRP-4C humanoid and a plastic box. It also uses the reference to test a joint torque controller in Choreonoid's AIST physics simulator.

## 1. Project files

The repository includes the source code, robot assets, and reference data. The commands below generate the `.cnoid` projects, exported motion sequences, controller library, and simulation results locally.

| File or directory | Purpose |
| --- | --- |
| `run.sh` | Runs the exporter, controller build, simulations, and GUI inside Docker. |
| `compose.browser.yaml` | Starts Choreonoid and a virtual desktop that you can access from a browser. |
| `export_motion.py` | Converts the reference data into Choreonoid motion sequences and generates the box model. |
| `run_stage.py` | Builds the scenario projects, verifies reference playback, and runs and saves batch simulations. |
| `HRP4CTrajectoryController.cpp` | Implements proportional–derivative (PD) torque control for 32 robot joints and logs tracking measurements. |
| `CMakeLists.txt` | Builds the Choreonoid controller plugin. The compiled library is `.build/HRP4CTrajectoryController.so`. |
| `assets/HRP4C/HRP4C.body` | Defines the robot's links, joints, physical properties, and sensors. `assets/HRP4C/mesh/` contains its geometry, materials, and textures. `assets/HRP4C/LICENSE` covers the robot assets. |
| `floor.body`, `plasticbox.body`, `plasticbox.obj` | Define the fixed floor, the physical box model, and the box's visual mesh. |
| `materials.yaml` | Sets the contact friction and restitution used in the dynamics scenarios. |
| `reference/` | Contains the input robot trajectory (`.pkl`), synchronized box trajectory (`.npz`), and source box mesh (`.obj`). |
| `robot_motion.seq`, `plasticbox_motion.seq` | Store the exported robot and box reference trajectories in Choreonoid BodyMotion format. |
| `replay.cnoid` | Loads the exported reference trajectories for playback on the TimeBar. |
| `hold.cnoid`, `track.cnoid`, `box.cnoid` | Configure the three controller tests in the AIST Simulator. |
| `replay_report.json` | Records the maximum differences between Choreonoid's TimeBar playback and the source reference data. |
| `dynamics/hold/`, `dynamics/track/`, `dynamics/box/` | Contain the recorded motions, controller logs, and simulation summaries for each scenario. |

## 2. How to run the project

Run the commands from the project directory. Docker runs Choreonoid in the IRSL image `repo.irsl.eiiris.tut.ac.jp/irsl_system:24.04_one`. Browser mode also requires Docker Compose.

The native `gui` mode and the batch `replay`, `hold`, `track`, and `box` commands need a local X11 display and a readable Xauthority file. Browser mode starts a virtual display through Compose. Both GUI modes use NVIDIA GPU rendering by default and require the NVIDIA Container Toolkit for that configuration. Set `HRP4C_DOCKER_RUNTIME=runc` before either GUI command to use software rendering. AIST physics runs on the CPU.

### Prepare and watch the reference motion

On a fresh clone, export the reference data and create the replay project.

```bash
bash run.sh export
bash run.sh replay
```

`export` writes the motion and box files. `replay` creates `replay.cnoid`, checks the playback against the reference frame by frame, and writes `replay_report.json`.

Open the generated project on the desktop and click **Play** on the **TimeBar**.

```bash
bash run.sh gui replay.cnoid
```

To use a browser, launch the virtual desktop and open [the local Choreonoid page](http://127.0.0.1:9999/vnc.html?autoconnect=1&resize=scale) on the same machine.

```bash
bash run.sh browser replay.cnoid
```

Run `bash run.sh browser-stop` when you finish using the virtual desktop.

### Build and run the dynamics scenarios

After exporting the reference files, build the controller in Release mode. Run each stage to create its `.cnoid` project and generate results on disk.

```bash
bash run.sh build
bash run.sh hold
bash run.sh track
bash run.sh box
```

Each command runs the simulation in batch mode and saves its output to `dynamics/<stage>/`.

| Output | What it contains |
| --- | --- |
| `report.json` | Tracking error, torque saturation, waist height and tilt, and foot force measurements. The `box` report also summarizes how far the box moved. |
| `controller.csv` | Controller measurements recorded every 1 ms of simulation time. |
| `robot_result.seq` | The robot's resulting motion as calculated by AIST. |
| `box_result.seq` | The box's resulting motion, produced by the `box` stage. |

To rerun a simulation interactively, open its project with `bash run.sh gui hold.cnoid`, `bash run.sh gui track.cnoid`, or `bash run.sh gui box.cnoid`. Click **Start Simulation** on the **SimulationBar**. After the run, use the **TimeBar** to inspect the recorded motion in Choreonoid.

## 3. Exporting `.pkl` and `.npz` to `.seq`

```bash
bash run.sh export
```

The exporter checks that the reference matches the HRP-4C joint and link names and that the robot and box frames share a timeline. It reorders the joint values by Choreonoid joint ID and converts the quaternion order from `(x, y, z, w)` to `(w, x, y, z)`.

| Input in `reference/` | Exported file | Contents |
| --- | --- | --- |
| `InterAct_LIGHT_plasticbox_hrp4c.pkl` | `robot_motion.seq` | The position and orientation of the robot's `WAIST` root and the angles of its 32 joints. |
| `InterAct_LIGHT_plasticbox_hrp4c.npz` | `plasticbox_motion.seq` | The position and orientation of the box. |

The supplied clip produces **162 frames at 30 fps** in each `.seq`. The same command copies `reference/plasticbox.obj` to the project root and generates `plasticbox.body` using a box-shaped collision model and an assumed mass of 1 kg. Running the exporter again replaces all four outputs.

## 4. Reference playback and controller-driven simulation

A **reference** is the prerecorded motion you want to preview or use as a target. This project has synchronized references for the robot and the box. In `replay`, Choreonoid directly applies their stored poses at each frame on the TimeBar. This is kinematic playback and runs without a controller.

For the dynamics scenarios, the first reference frame sets the robot's initial pose. The PD controller compares each joint's actual angle and velocity to its targets, computes a torque, and clamps it to the joint's torque limits. AIST calculates the robot's actual motion from those torques, gravity, and contacts.

| Stage | How it uses the reference |
| --- | --- |
| `hold` | Uses the first frame's joint angles as fixed targets for 1 second. |
| `track` | Follows the changing joint angle targets in `robot_motion.seq`, interpolating between frames. The supplied clip runs for 5.4 seconds. |
| `box` | Uses the same joint targets as `track`. The first box pose is adjusted vertically to place the collision shape on the floor. The box then moves under gravity and contact forces. |

For example, a lift in `replay` shows the box poses from the reference. In `box`, the robot must physically lift the box through contact. Compare `plasticbox_motion.seq` with `dynamics/box/box_result.seq` to see the reference and simulated box motions.
