from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    lateral_footprint = LaunchConfiguration("lateral_footprint")
    lateral_overlap = LaunchConfiguration("lateral_overlap")
    republish_period = LaunchConfiguration("republish_period")
    use_rviz = LaunchConfiguration("use_rviz")

    rviz_config = PathJoinSubstitution(
        [
            FindPackageShare("polygon_coverage_ros2"),
            "rviz",
            "interactive_coverage.rviz",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "lateral_footprint",
                default_value="1.0",
                description="Width covered by one sweep line in metres.",
            ),
            DeclareLaunchArgument(
                "lateral_overlap",
                default_value="0.10",
                description="Fractional overlap between adjacent sweep lines.",
            ),
            DeclareLaunchArgument(
                "republish_period",
                default_value="1.0",
                description="Seconds between route republishes for RViz.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz with the interactive configuration.",
            ),

            # Creates a valid TF tree while retaining map as the working frame.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="world_to_map_static_transform",
                arguments=[
                    "--x", "0",
                    "--y", "0",
                    "--z", "0",
                    "--roll", "0",
                    "--pitch", "0",
                    "--yaw", "0",
                    "--frame-id", "world",
                    "--child-frame-id", "map",
                ],
                output="screen",
            ),

            Node(
                package="polygon_coverage_ros2",
                executable="coverage_planner",
                name="coverage_planner",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
            ),

            Node(
                package="polygon_coverage_ros2",
                executable="interactive_coverage_client",
                name="interactive_coverage_client",
                parameters=[
                    {
                        "lateral_footprint": ParameterValue(
                            lateral_footprint,
                            value_type=float,
                        ),
                        "lateral_overlap": ParameterValue(
                            lateral_overlap,
                            value_type=float,
                        ),
                        "republish_period": ParameterValue(
                            republish_period,
                            value_type=float,
                        ),
                    }
                ],
                output="screen",
            ),

            Node(
                package="rviz2",
                executable="rviz2",
                name="interactive_coverage_rviz",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
                output="screen",
            ),
        ]
    )
