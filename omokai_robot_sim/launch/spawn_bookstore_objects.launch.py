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

    # RELIABLE_VISUAL_OBJECT_SPAWN_V1
    # Keep the proven visual-model loading schedule while
    # the remaining navigation startup runs in parallel.

    # FULL_FAST_SAFE_ENTITY_STARTUP_V2
    # Every original entity remains enabled. Short staggered
    # waits prevent a simultaneous Gazebo creation spike.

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

    human_collision_proxy = os.path.join(
        models_dir,
        'human_collision_proxy',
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
        TimerAction(
            period=3.0,
            actions=[
                spawn_entity(
                    name='walking_person_1',
                    model_path=walking_actor,
                    x=-0.5924210548400879,
                    y=6.582104206085205,
                    z=1.03,
                    roll=0.0,
                    pitch=0.0,
                    yaw=-1.57
                )
            ]
        ),

        # ==================================================
        # INVISIBLE HUMAN COLLISION PROXY
        # ==================================================
        # This is the real collision body.
        # It follows walking_person_1 using the Gazebo collision proxy plugin.
        TimerAction(
            period=3.5,
            actions=[
                spawn_entity(
                    name='walking_person_collision_1',
                    model_path=human_collision_proxy,
                    x=-0.5924210548400879,
                    y=6.582104206085205,
                    z=0.85,
                    roll=0.0,
                    pitch=0.0,
                    yaw=-1.57
                )
            ]
        ),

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
                    x=-3.5534121990203857,
                    y=-5.041897964477539,
                    z=0.08,
                    roll=0.0,
                    pitch=0.0,
                    yaw=0.0
                )
            ]
        ),
    ])
