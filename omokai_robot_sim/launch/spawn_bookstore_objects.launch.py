import os

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def spawn_entity(name, model_path, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return Node(
        package='ros_gz_sim',
        executable='create',
        name=f'spawn_{name}',
        arguments=[
            '-world', 'default',
            '-file', model_path,
            '-name', name,
            '-x', str(x),
            '-y', str(y),
            '-z', str(z),
            '-R', str(roll),
            '-P', str(pitch),
            '-Y', str(yaw),
        ],
        output='screen'
    )


def generate_launch_description():
    home = os.path.expanduser('~')

    models_dir = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_description',
        'models'
    )

    walking_actor = os.path.join(
        models_dir,
        'walking_actor',
        'Walking actor',
        'model.sdf'
    )

    human_proxy = os.path.join(
        models_dir,
        'human_proxy',
        'model.sdf'
    )

    water_bottle = os.path.join(
        models_dir,
        'omokai_water_bottle',
        'Water Bottle',
        'model.sdf'
    )

    lunch_bag = os.path.join(
        models_dir,
        'omokai_lunch_bag',
        'Digital_Camo_Double_Decker_Lunch_Bag',
        'model.sdf'
    )

    dry_bag = os.path.join(
        models_dir,
        'omokai_dry_bag',
        'Small Dry Bag',
        'model.sdf'
    )

    return LaunchDescription([

        # ==================================================
        # VISIBLE HUMAN ACTOR
        # ==================================================
        # This is only the visual human.
        # It will later follow walking_person_proxy_1.
        TimerAction(
            period=3.0,
            actions=[
                spawn_entity(
                    name='walking_person_1',
                    model_path=walking_actor,
                    x=0.8579,
                    y=2.4134,
                    z=1.03,
                    roll=0.0,
                    pitch=0.0,
                    yaw=0.0
                )
            ]
        ),

        # ==================================================
        # HUMAN PROXY MODEL
        # ==================================================
        # This is the real collision / tracking / navigation body.
        # Robot avoidance and RViz marker should use this.
#        TimerAction(
#           period=3.5,
#            actions=[
#                spawn_entity(
#                   name='walking_person_proxy_1',
#                   model_path=human_proxy,
#                    x=0.8579,
#                   y=2.4134,
#                    z=0.85,
#                    roll=0.0,
#                    pitch=0.0,
#                    yaw=0.0
#                )
#            ]
#        ),

        # ==================================================
        # BOOKSTORE OBJECTS
        # ==================================================

        TimerAction(
            period=5.0,
            actions=[
                spawn_entity(
                    name='water_bottle_1',
                    model_path=water_bottle,
                    x=-6.0957,
                    y=6.2620,
                    z=0.13,
                    roll=1.5708,
                    pitch=0.0,
                    yaw=0.0
                )
            ]
        ),

        TimerAction(
            period=7.0,
            actions=[
                spawn_entity(
                    name='lunch_bag_1',
                    model_path=lunch_bag,
                    x=5.5138,
                    y=0.8817,
                    z=0.08,
                    roll=0.0,
                    pitch=0.0,
                    yaw=0.0
                )
            ]
        ),

        TimerAction(
            period=9.0,
            actions=[
                spawn_entity(
                    name='dry_bag_1',
                    model_path=dry_bag,
                    x=-5.4794,
                    y=-5.6306,
                    z=0.08,
                    roll=0.0,
                    pitch=0.0,
                    yaw=0.0
                )
            ]
        ),
    ])
