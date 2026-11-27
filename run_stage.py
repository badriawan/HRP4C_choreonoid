"""Build and verify HRP-4C projects inside Choreonoid 2.3's Python plugin."""

import csv
import json
import os
from pathlib import Path
import pickle
import sys
import traceback

import numpy as np
import yaml
import cnoid.Util  # Register utility types before loading the application bindings.
from cnoid.Base import ProjectManager, RootItem, TimeBar
from cnoid.BodyPlugin import AISTSimulatorItem, BodyItem, BodyMotionItem, SimpleControllerItem, WorldItem


FOLDER = Path(__file__).resolve().parent
ROBOT_MODEL = FOLDER / "assets/HRP4C/HRP4C.body"
CLIP = "InterAct_LIGHT_plasticbox_hrp4c"
SOURCE = FOLDER / "reference"
FPS = 30
STEP = 0.001
MATERIALS = FOLDER / "materials.yaml"


def load_item(item, path, parent, name):
    if not item.load(str(path), parent) or not parent.addChildItem(item):
        raise RuntimeError(f"Cannot load {path}")
    item.name = name
    item.setChecked(True)
    return item


def setup_world():
    world = WorldItem()
    world.name = "World"
    RootItem.instance.addChildItem(world)
    robot = load_item(BodyItem(), ROBOT_MODEL, world, "HRP-4C")
    floor = load_item(BodyItem(), FOLDER / "floor.body", world, "Floor")
    return world, robot, floor


def select_motion(model, filename, name):
    item = load_item(BodyMotionItem(), FOLDER / filename, model, name)
    item.setSelected(True)
    return item


def save_project(path):
    temporary = path.with_name(f".{path.stem}.tmp.cnoid")
    if not ProjectManager.instance.saveProject(str(temporary)):
        raise RuntimeError(f"Cannot save {path}")
    temporary.replace(path)


def write_report(path, report):
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    os.write(1, (json.dumps(report, indent=2) + "\n").encode())


def load_reference():
    with (SOURCE / f"{CLIP}.pkl").open("rb") as stream:
        robot = pickle.load(stream)
    with np.load(SOURCE / f"{CLIP}.npz") as arrays:
        box = dict(arrays)
    return robot, box


def rotation_matrices(xyzw):
    xyz = xyzw[:, :3]
    w = xyzw[:, 3]
    x, y, z = xyz.T
    zero = np.zeros_like(x)
    cross = np.stack((zero, -z, y, z, zero, -x, -y, x, zero), axis=1).reshape(-1, 3, 3)
    return np.eye(3) + 2 * (w[:, None, None] * cross + cross @ cross)


def validate_replay(robot, box, robot_motion, box_motion):
    source, box_source = load_reference()
    frames = len(source["root_pos"])
    for item, joints in ((robot_motion, 32), (box_motion, 0)):
        sequence = item.motion
        if (sequence.numFrames, sequence.frameRate, sequence.numJoints, sequence.numLinks) != (
            frames, FPS, joints, 1
        ):
            raise RuntimeError(f"Unexpected sequence dimensions for {item.name}")

    joints = [robot.body.link(name) for name in source["dof_names"]]
    links = [robot.body.link(name) for name in source["link_body_list"]]
    rotations = rotation_matrices(source["root_rot"])
    box_rotations = rotation_matrices(box_source["rot"])
    timebar = TimeBar.instance
    if (timebar.frameRate, timebar.playbackFrameRate, timebar.minTime, timebar.maxTime) != (
        3000, FPS, 0, frames / FPS
    ):
        raise RuntimeError("The saved replay project did not restore the timeline settings")
    errors = np.zeros(6)
    for index, timestamp in enumerate(box_source["source_time_s"]):
        # Seek inside the frame interval to avoid truncation at floating-point boundaries.
        timebar.setTime(float(timestamp + 0.5 / FPS), TimeBar.Round)
        root = robot.body.rootLink
        box_root = box.body.rootLink
        local_pos = (np.array([link.translation for link in links]) - root.translation) @ root.rotation
        frame_errors = [
            np.max(np.abs(root.translation - source["root_pos"][index])),
            np.max(np.abs(root.rotation - rotations[index])),
            np.max(np.abs(np.array([joint.q for joint in joints]) - source["dof_pos"][index])),
            np.max(np.abs(local_pos - source["local_body_pos"][index])),
            np.max(np.abs(box_root.translation - box_source["trans"][index])),
            np.max(np.abs(box_root.rotation - box_rotations[index])),
        ]
        errors = np.maximum(errors, frame_errors)
    if not np.isfinite(errors).all() or (errors > 1e-7).any():
        raise RuntimeError(f"Native time-bar playback disagrees with the reference: {errors}")

    timebar.setTime(0)
    keys = ["root_position_m", "root_rotation_matrix", "joint_angle_rad", "link_position_local_m",
            "box_position_m", "box_rotation_matrix"]
    return {
        "frames": frames,
        "fps": FPS,
        "robot_joints": len(joints),
        "robot_links": len(links),
        "native_timebar_max_abs_error": dict(zip(keys, map(float, errors))),
    }


def replay(prepare):
    if prepare:
        world, robot, _ = setup_world()
        box = load_item(BodyItem(), FOLDER / "plasticbox.body", world, "Plastic box")
        motion = select_motion(robot, "robot_motion.seq", "GMR robot reference").motion
        select_motion(box, "plasticbox_motion.seq", "Recorded box reference")
        timebar = TimeBar.instance
        timebar.setFrameRate(3000)
        timebar.setPlaybackFrameRate(FPS)
        timebar.setTimeRange(0, motion.numFrames / FPS)
        timebar.setTime(0)
        save_project(FOLDER / "replay.cnoid")
        return
    robot = RootItem.instance.findItem("World/HRP-4C")
    box = RootItem.instance.findItem("World/Plastic box")
    if robot is None or box is None:
        raise RuntimeError("The saved replay project did not load both bodies")
    report = validate_replay(robot, box, robot.findItem(BodyMotionItem), box.findItem(BodyMotionItem))
    write_report(FOLDER / "replay_report.json", report)


def pose_body(item, position, rotation):
    item.body.rootLink.setTranslation(position)
    item.body.rootLink.setRotation(rotation)
    item.body.calcForwardKinematics()
    item.storeInitialState()
    item.notifyKinematicStateChange()


def root_trajectory(path):
    sequence = yaml.safe_load(path.read_text())
    links = next(part for part in sequence["components"] if part["content"] == "LinkPosition")
    return np.asarray(links["frames"], dtype=float)[:, 0]


def save_motion(item, path):
    result = item.findItem(BodyMotionItem)
    if result is None or result.motion.numFrames < 2 or not result.motion.save(str(path)):
        raise RuntimeError(f"AIST produced no usable result for {item.name}")
    return root_trajectory(path)


def tracking_summary(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise RuntimeError("Controller produced no measurements")
    def read(key):
        return np.asarray([float(row[key]) for row in rows])

    saturated = read("saturated_joints")
    roll_pitch = np.rad2deg(read("waist_tilt_rad"))
    return {
        "controller_samples": len(rows),
        "last_sample_s": float(read("time_s")[-1]),
        "joint_tracking_rmse_rad": float(np.sqrt(np.mean(read("rmse_rad") ** 2))),
        "max_joint_tracking_error_rad": float(read("max_error_rad").max()),
        "max_effort_limit_ratio": float(read("max_effort_ratio").max()),
        "fraction_of_steps_with_saturated_joints": float(np.mean(saturated > 0)),
        "max_waist_tilt_deg": float(roll_pitch.max()),
        "foot_sensor_world_z_n": {
            side: {"min": float(values.min()), "max": float(values.max())}
            for side in ("left", "right") for values in [read(f"{side}_foot_sensor_world_z_n")]
        },
    }


def box_parameters():
    model = yaml.safe_load((FOLDER / "plasticbox.body").read_text())
    box_link = model["links"][0]
    collider = box_link["elements"][1]["elements"][0]
    center = np.asarray(collider["translation"])
    half_size = np.asarray(collider["geometry"]["size"]) / 2
    return center, half_size, float(box_link["mass"])


def box_bottom(positions, rotations):
    center, half_size, _ = box_parameters()
    vertical_axis = rotations[:, 2, :]
    return positions[:, 2] + vertical_axis @ center - np.abs(vertical_axis) @ half_size


def box_start(box_source):
    rotations = rotation_matrices(box_source["rot"][:1])
    position = box_source["trans"][0].copy()
    bottom = box_bottom(position[None, :], rotations)[0]
    position[2] -= bottom
    return position, rotations[0], -float(bottom)


def configure_dynamics(stage, source, box_source, duration, controller_log):
    library = FOLDER / ".build/HRP4CTrajectoryController.so"
    if not library.is_file():
        raise RuntimeError("Run bash run.sh build before the dynamics stages")
    world, robot, _ = setup_world()
    world.setDefaultMaterialTableFile(str(MATERIALS))
    for name, angle in zip(source["dof_names"], source["dof_pos"][0]):
        robot.body.link(name).q = float(angle)
    pose_body(robot, source["root_pos"][0], rotation_matrices(source["root_rot"])[0])

    controller = SimpleControllerItem()
    controller.name = "HRP-4C joint torque tracking"
    controller.setController(str(library))
    mode = "hold" if stage == "hold" else "track"
    controller.setOptions(f"motion={FOLDER / 'robot_motion.seq'} mode={mode} log={controller_log}")
    robot.addChildItem(controller)

    if stage == "box":
        box = load_item(BodyItem(), FOLDER / "plasticbox.body", world, "Plastic box (dynamic)")
        position, rotation, _ = box_start(box_source)
        pose_body(box, position, rotation)

    sim = AISTSimulatorItem()
    sim.name = "AIST Simulator"
    sim.setTimeStep(STEP)
    sim.setTimeRangeMode(sim.SpecifiedTime)
    sim.setTimeLength(duration)
    sim.setRecordingMode(sim.FullRecording)
    sim.setDeviceStateOutputEnabled(False)
    sim.setRealtimeSyncMode(sim.NonRealtimeSync)
    world.addChildItem(sim)
    sim.setSelected(True)
    save_project(FOLDER / f"{stage}.cnoid")


def dynamics(stage, prepare):
    output = FOLDER / "dynamics" / stage
    output.mkdir(parents=True, exist_ok=True)
    controller_log = output / "controller.csv"
    source, box_source = load_reference()
    duration = 1.0 if stage == "hold" else len(source["root_pos"]) / FPS
    if prepare:
        configure_dynamics(stage, source, box_source, duration, controller_log)
        return

    root = RootItem.instance
    robot = root.findItem("World/HRP-4C")
    box = root.findItem("World/Plastic box (dynamic)") if stage == "box" else None
    sim = root.findItem(AISTSimulatorItem)
    if robot is None or sim is None or (stage == "box" and box is None):
        raise RuntimeError(f"The saved project for {stage} is missing its bodies or simulator")

    def on_finished(forced):
        try:
            if forced:
                raise RuntimeError("AIST stopped before the requested duration")
            roots = save_motion(robot, output / "robot_result.seq")
            summary = tracking_summary(controller_log)
            if summary["last_sample_s"] < duration - 3 * STEP:
                raise RuntimeError("The controller did not run for the requested duration")
            material = yaml.safe_load(MATERIALS.read_text())["contact_materials"][0]
            summary.update({
                "stage": stage,
                "engine": "Choreonoid AIST Forward dynamics",
                "duration_s": duration,
                "time_step_s": STEP,
                "static_friction": material["static_friction"],
                "dynamic_friction": material["dynamic_friction"],
                "initial_waist_height_m": float(roots[0, 2]),
                "min_waist_height_m": float(roots[:, 2].min()),
                "final_waist_height_m": float(roots[-1, 2]),
            })
            if box is not None:
                roots = save_motion(box, output / "box_result.seq")
                _, _, box_initial_offset = box_start(box_source)
                base_clearance = box_bottom(roots[:, :3], rotation_matrices(roots[:, [4, 5, 6, 3]]))
                summary["box"] = {
                    "mass_kg_assumed": box_parameters()[2],
                    "initial_z_offset_to_seat_collision_proxy_m": box_initial_offset,
                    "max_root_height_increase_m": float(roots[:, 2].max() - roots[0, 2]),
                    "max_collision_proxy_clearance_above_floor_m": float(base_clearance.max()),
                    "reference_max_rise_m": float(box_source["trans"][:, 2].max() - box_source["trans"][0, 2]),
                }
            write_report(output / "report.json", summary)
        except Exception:
            os.write(2, traceback.format_exc().encode())
            exit_batch(1)
        exit_batch(0)

    sim.sigSimulationFinished.connect(on_finished)
    if not sim.startSimulation():
        raise RuntimeError("AIST did not start. Inspect the Choreonoid Message View.")


def exit_batch(status):
    # The IRSL 2.3 image can fault during GUI/plugin teardown even in no-window mode.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(status)


try:
    stage = os.environ.get("HRP4C_STAGE", "replay")
    prepare = os.environ.get("HRP4C_PHASE") == "prepare"
    if stage == "replay":
        replay(prepare)
        exit_batch(0)
    dynamics(stage, prepare)
    if prepare:
        exit_batch(0)
except Exception:
    os.write(2, traceback.format_exc().encode())
    exit_batch(1)
