#!/usr/bin/env python3
"""Capture native Gazebo depth/lidar from a stepped set of matched viewpoints.

Run each split and smoke condition in a separate process / transport partition.
The sensor rigs have no visual or collision geometry. They sample the same
piecewise hover, yaw and translation sequence in both scenes.
"""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np


def views(split):
    # Evaluation-only poses looking through the original emitter towards the plant.
    d = 0 if split == "calibration" else .35
    return [(2.5 + d, 3.5, 5 + d, 1.07 + .1*d),
            (2.5 + d, 3.5, 5 + d, 1.28 + .1*d),
            (2.5 + d, 3.5, 5 + d, 1.49 + .1*d),
            (2.5 + d, 3.95, 5 + d, 1.49 + .1*d),
            (2.5 + d, 4.4, 5 + d, 1.49 + .1*d)]


def field(element, name, text):
    found = element.find(name)
    if found is None:
        found = ET.SubElement(element, name)
    found.text = str(text)


def prepare(gzroot, folder, split, condition):
    source = gzroot / "worlds/powerplant.sdf"
    tree = ET.parse(source)
    world = tree.find("world")
    emitter = world.find(".//particle_emitter[@name='smoke_emitter']")
    if emitter is None:
        raise ValueError("world has no smoke_emitter")
    if condition == "clean":
        field(emitter, "emitting", "false")
    depth = ET.parse(gzroot / "models/OakD-Lite/model.sdf").find(".//sensor[@type='depth_camera']")
    vehicle = ET.parse(gzroot / "models/x500_depth/model.sdf")
    lidar = vehicle.find(".//sensor[@name='mapping_lidar']")
    mount = np.fromstring(vehicle.findtext(".//include[uri='model://OakD-Lite']/pose"), sep=" ")
    mounts = {"depth": mount + np.fromstring(depth.findtext("pose"), sep=" "),
              "lidar": np.fromstring(vehicle.findtext(".//link[@name='mapping_lidar_link']/pose"), sep=" ")
                       + np.fromstring(lidar.findtext("pose"), sep=" ")}
    if any(np.any(pose[3:] != 0) for pose in mounts.values()):
        raise ValueError("rig composition expects untranslated sensor axes")
    for index, (x, y, z, yaw) in enumerate(views(split)):
        model = ET.SubElement(world, "model", name=f"voxel_replay_{index}")
        field(model, "static", "true")
        field(model, "pose", f"{x} {y} {z} 0 0 {yaw}")
        link = ET.SubElement(model, "link", name="sensors")
        for kind, original in (("depth", depth), ("lidar", lidar)):
            sensor = copy.deepcopy(original)
            field(sensor, "pose", " ".join(str(v) for v in mounts[kind]))
            field(sensor, "topic", f"/voxel_replay/{index}/{kind}")
            field(sensor, "update_rate", 3)
            field(sensor, "visualize", "false")
            if kind == "depth":
                field(sensor.find("camera"), "camera_info_topic", f"/voxel_replay/{index}/info")
            link.append(sensor)
    world_path = folder / "world.sdf"
    tree.write(world_path, encoding="utf-8", xml_declaration=True)
    return source, world_path, {k: v[:3].tolist() for k, v in mounts.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-root", type=Path, default=Path("/home/pawn/drone-simulation"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--split", choices=("calibration", "holdout"), required=True)
    parser.add_argument("--condition", choices=("clean", "smoke"), required=True)
    parser.add_argument("--warmup-s", type=float, default=20)
    parser.add_argument("--frames-per-view", type=int, default=5)
    parser.add_argument("--timeout-s", type=float, default=180)
    args = parser.parse_args()
    if args.frames_per_view < 2 or args.warmup_s < 0:
        parser.error("invalid warmup or frame count")
    folder = args.out.resolve() / args.split / args.condition
    folder.mkdir(parents=True, exist_ok=False)
    root = args.px4_root.resolve() / "Tools/simulation/gz"
    source, world, mounts = prepare(root, folder, args.split, args.condition)
    os.environ.update(GZ_PARTITION=f"voxel_replay_{uuid.uuid4().hex}", GZ_IP="127.0.0.1",
                      GZ_SIM_RESOURCE_PATH=str(root / "models"), SDF_PATH=str(root / "models"))
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image, R_FLOAT32
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.camera_info_pb2 import CameraInfo
    node = Node()
    poses = views(args.split)
    info, samples, errors = {}, {}, []
    captured = {}
    def receive(m, i, kind):
        try:
            if kind == "info":
                info[i] = list(m.intrinsics.k)
                return
            ns = m.header.stamp.sec * 10**9 + m.header.stamp.nsec
            # Exactly one view contributes for each time interval; all source data
            # keep the original simulation sample stamps.
            tick = round((ns * 1.e-9 - args.warmup_s) * 3)
            if not 0 <= tick < len(poses) * args.frames_per_view or tick // args.frames_per_view != i:
                return
            if abs(ns * 1.e-9 - (args.warmup_s + tick / 3)) > .13:
                return
            tag = (tick, kind)
            if tag in captured:
                return
            name = f"{tick:03}_{kind}.f32"
            if kind == "depth":
                if m.pixel_format_type != R_FLOAT32 or m.step != 4*m.width or len(m.data) != m.step*m.height:
                    raise ValueError("invalid native depth format")
                data = m.data
                params = dict(width=int(m.width), height=int(m.height))
            else:
                if m.vertical_count != 1 or len(m.ranges) != m.count:
                    raise ValueError("expected single-row native lidar")
                data = np.asarray(m.ranges, dtype="<f4").tobytes()
                params = dict(count=m.count, angle_min=m.angle_min, angle_step=m.angle_step,
                              range_min=m.range_min, range_max=m.range_max)
            (folder/name).write_bytes(data)
            captured[tag] = dict(tick=tick, view=i, kind=kind, stamp_ns=ns, file=name, **params)
        except Exception as error:
            errors.append(str(error))
    for i in range(len(poses)):
        for kind, cls in (("depth", Image), ("lidar", LaserScan), ("info", CameraInfo)):
            topic = f"/voxel_replay/{i}/{kind}"
            samples[topic] = lambda m, i=i, kind=kind: receive(m, i, kind)
            if not node.subscribe(cls, topic, samples[topic]):
                raise RuntimeError(f"failed to subscribe {topic}")
    seed = 301 if args.split == "calibration" else 1721
    command = ["gz", "sim", "-s", "-r", "-v", "2", "--seed", str(seed), str(world)]
    if not os.environ.get("DISPLAY"):
        command.insert(-1, "--headless-rendering")
    with (folder/"gazebo.log").open("w") as log:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + args.timeout_s
            expected = 2 * len(poses) * args.frames_per_view
            while len(captured) < expected or len(info) < len(poses):
                if errors or child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"capture incomplete: {len(captured)}/{expected}, camera_info {len(info)}, "
                                       f"error {errors[:1]}, exit {child.poll()}, see {folder}/gazebo.log")
                time.sleep(.1)
        finally:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
    frames = sorted(captured.values(), key=lambda r: (r["stamp_ns"], r["kind"]))
    for row in frames:
        if row["kind"] == "depth":
            row["K"] = info[row["view"]]
    manifest = dict(format=1, split=args.split, condition=args.condition, seed=seed,
                    original_world=str(source), world_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    visual_mesh_sha256=hashlib.sha256((root/"models/power-plant/meshes/power-plant.stl").read_bytes()).hexdigest(),
                    poses=poses, mounts=mounts, phases=["hover", "yaw", "yaw", "translation", "translation"],
                    warmup_s=args.warmup_s, frames_per_view=args.frames_per_view, frames=frames)
    (folder/"clip.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(folder/"clip.json", flush=True)


if __name__ == "__main__":
    main()
