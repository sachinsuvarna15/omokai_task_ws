import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction


def spawn_entity(name, model_path, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return ExecuteProcess(
        cmd=[
            "ros2", "run", "ros_gz_sim", "create",
            "-name", name,
            "-file", model_path,
            "-x", str(x),
            "-y", str(y),
            "-z", str(z),
            "-R", str(roll),
            "-P", str(pitch),
            "-Y", str(yaw),
        ],
        output="screen",
    )


def generate_launch_description():
    base = os.path.expanduser(
        "~/omokai_ws/src/omokai_bringup/models"
    )

    walking_actor = os.path.join(
        base,
        "actors",
        "walking_actor",
        "Walking actor",
        "model.sdf",
    )

    return LaunchDescription([
        TimerAction(
            period=8.0,
            actions=[
                spawn_entity(
                    "walking_person_1",
                    walking_actor,
                    0.8579,
                    2.4134,
                    0.95,
                    0.0,
                    0.0,
                    0.0,
                ),
            ],
        ),
    ])
