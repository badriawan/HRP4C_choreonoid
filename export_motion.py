"""Export the trusted local HRP-4C GMR reference as Choreonoid Body Motion files."""

import argparse
import json
from pathlib import Path
import pickle
import shutil

import numpy as np
import yaml


HERE = Path(__file__).resolve().parent
DEFAULT_SOURCE = HERE / "reference"
DEFAULT_BODY = HERE / "assets/HRP4C/HRP4C.body"
STEM = "InterAct_LIGHT_plasticbox_hrp4c"


def read_motion(source, body_file):
    body = yaml.safe_load(body_file.read_text())
    links = body["links"]
    joint_links = sorted(
        (link for link in links if link["joint_type"] == "revolute"),
        key=lambda link: link["joint_id"],
    )
    if body["root_link"] != "WAIST" or [link["joint_id"] for link in joint_links] != list(range(32)):
        raise ValueError("Expected HRP-4C with the WAIST root and 32 contiguous joint IDs")

    with (source / f"{STEM}.pkl").open("rb") as stream:
        robot = pickle.load(stream)
    joint_names = robot["dof_names"]
    if len(joint_names) != 32 or set(joint_names) != {link["name"] for link in joint_links}:
        raise ValueError("Robot trajectory joint names do not match the Choreonoid model")
    if set(robot["link_body_list"]) != {link["name"] for link in links}:
        raise ValueError("Robot trajectory link names do not match the Choreonoid model")

    fps = float(robot["fps"])
    root_pos, root_rot, angles = (np.asarray(robot[key], dtype=float) for key in ("root_pos", "root_rot", "dof_pos"))
    with np.load(source / f"{STEM}.npz") as box:
        box_pos, box_rot, times = (np.asarray(box[key], dtype=float) for key in ("trans", "rot", "source_time_s"))

    if not np.isfinite(fps) or fps <= 0 or times.ndim != 1 or not times.size:
        raise ValueError("Expected a nonempty trajectory at a positive frame rate")
    count = len(times)
    arrays = (root_pos, root_rot, angles, box_pos, box_rot, times)
    shapes = ((count, 3), (count, 4), (count, 32), (count, 3), (count, 4), (count,))
    if any(array.shape != shape or not np.isfinite(array).all() for array, shape in zip(arrays, shapes)):
        raise ValueError("Expected finite, frame-aligned robot and box poses")
    if not np.allclose(times, np.arange(count) / fps, rtol=0, atol=1e-7):
        raise ValueError("Object timestamps do not match the robot timeline")
    for rotation in (root_rot, box_rot):
        if not np.allclose(np.linalg.norm(rotation, axis=1), 1, rtol=0, atol=1e-6):
            raise ValueError("Pose quaternions must have unit length")

    joint_columns = [joint_names.index(link["name"]) for link in joint_links]
    robot_pose = np.column_stack((root_pos, root_rot[:, [3, 0, 1, 2]]))
    box_pose = np.column_stack((box_pos, box_rot[:, [3, 0, 1, 2]]))
    return fps, robot_pose, angles[:, joint_columns], box_pose


def write_sequence(path, fps, poses, angles=None):
    with path.open("w") as stream:
        stream.write(
            "type: CompositeSeq\ncontent: BodyMotion\nformatVersion: 2\n"
            f"frameRate: {fps:g}\nnumFrames: {len(poses)}\ncomponents:\n"
            "  - type: MultiSE3Seq\n    content: LinkPosition\n    numParts: 1\n"
            "    SE3Format: XYZQWQXQYQZ\n    frames:\n"
        )
        for pose in poses.tolist():
            stream.write(f"      - {json.dumps([pose])}\n")
        if angles is not None:
            stream.write(
                f"  - type: MultiValueSeq\n    content: JointDisplacement\n"
                f"    numParts: {angles.shape[1]}\n    frames:\n"
            )
            for row in angles.tolist():
                stream.write(f"      - {json.dumps(row)}\n")


def box_description(mesh_file, mass):
    # Fit the collision envelope in the same local frame as the scaled visual mesh.
    with mesh_file.open() as stream:
        vertices = np.asarray([line.split()[1:4] for line in stream if line.startswith("v ")], dtype=float)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all():
        raise ValueError("Expected finite OBJ vertices in the box mesh")
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    center = (lower + upper) / 2
    size = upper - lower
    if np.any(size <= 0):
        raise ValueError("Expected a box mesh with nonzero extent on every axis")
    x, y, z = size
    inertia = np.diag([y * y + z * z, x * x + z * z, x * x + y * y]) * mass / 12
    return (
        "# Provisional mass and uniform box inertia. Collision uses the scaled OBJ bounds.\n"
        "format: ChoreonoidBody\nformat_version: 2.0\nangle_unit: degree\nname: PlasticBox\n"
        "root_link: BOX\nlinks:\n"
        "  - name: BOX\n    joint_type: free\n"
        f"    mass: {mass:g}\n    center_of_mass: {json.dumps(center.tolist())}\n"
        f"    inertia: {json.dumps(inertia.ravel().tolist())}\n"
        "    elements:\n"
        "      - type: Visual\n        elements:\n"
        "          - { type: Resource, uri: plasticbox.obj }\n"
        "      - type: Collision\n        elements:\n"
        "          - type: Shape\n"
        f"            translation: {json.dumps(center.tolist())}\n"
        "            geometry:\n              type: Box\n"
        f"              size: {json.dumps(size.tolist())}\n"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--robot-body", type=Path, default=DEFAULT_BODY)
    parser.add_argument("--output-dir", type=Path, default=HERE)
    parser.add_argument("--box-mass-kg", type=float, default=1.0, help="Provisional plastic box mass (default: 1 kg)")
    args = parser.parse_args()
    if not np.isfinite(args.box_mass_kg) or args.box_mass_kg <= 0:
        parser.error("--box-mass-kg must be finite and positive")

    fps, robot_pose, angles, box_pose = read_motion(args.source_dir, args.robot_body)
    mesh_file = args.source_dir / "plasticbox.obj"
    body = box_description(mesh_file, args.box_mass_kg)
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(mesh_file, output / "plasticbox.obj")
    (output / "plasticbox.body").write_text(body)
    write_sequence(output / "robot_motion.seq", fps, robot_pose, angles)
    write_sequence(output / "plasticbox_motion.seq", fps, box_pose)
    print(f"Exported {len(robot_pose)} frames at {fps:g} Hz to {output}")


if __name__ == "__main__":
    main()
