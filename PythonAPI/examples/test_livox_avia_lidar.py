#!/usr/bin/env python3

import argparse
import time

import numpy as np
import carla

LIVOX_POINT_DTYPE = np.dtype(
    [
        ("x", np.float32),
        ("y", np.float32),
        ("z", np.float32),
        ("intensity", np.float32),
        ("tag", np.uint8),
        ("line", np.uint8),
        ("timestamp", np.float64),
    ]
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=2000, type=int)
    parser.add_argument("--duration", default=5.0, type=float)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)

    world = client.get_world()
    bp_lib = world.get_blueprint_library()

    bp = bp_lib.find("sensor.lidar.livox_avia")

    vehicle_bp = bp_lib.filter("vehicle.*")[0]
    spawn_point = world.get_map().get_spawn_points()[0]
    vehicle = world.spawn_actor(vehicle_bp, spawn_point)

    lidar_tf = carla.Transform(
        carla.Location(x=0.0, y=0.0, z=2.0),
        carla.Rotation(pitch=0.0, yaw=0.0, roll=0.0),
    )

    lidar = world.spawn_actor(bp, lidar_tf, attach_to=vehicle)

    stat = {
        "frames": 0,
        "points": 0,
    }

    def callback(data):
        points = np.frombuffer(data.raw_data, dtype=LIVOX_POINT_DTYPE)

        stat["frames"] += 1
        stat["points"] += points.shape[0]

        if points.size == 0:
            if stat["frames"] <= 10:
                print(
                    f"frame={data.frame}, "
                    f"points=0, "
                    f"channels={data.channels}"
                )
            return

        if stat["frames"] <= 10:
            x, y, z = points["x"], points["y"], points["z"]
            yaw = np.degrees(np.arctan2(y, x))
            pitch = np.degrees(np.arctan2(z, np.sqrt(x * x + y * y)))
            print(
                f"frame={data.frame}, "
                f"points={points.shape[0]}, "
                f"channels={data.channels}, "
                f"yaw_fov≈{yaw.max() - yaw.min():.2f}, "
                f"pitch_fov≈{pitch.max() - pitch.min():.2f}, "
                f"first_line={int(points['line'][0])}, "
                f"first_tag={int(points['tag'][0])}"
            )

    lidar.listen(callback)

    try:
        start = time.time()
        while time.time() - start < args.duration:
            world.wait_for_tick()
    finally:
        lidar.stop()
        lidar.destroy()
        vehicle.destroy()

    print("frames:", stat["frames"])
    print("points:", stat["points"])
    print("approx points/s:", stat["points"] / args.duration)


if __name__ == "__main__":
    main()
