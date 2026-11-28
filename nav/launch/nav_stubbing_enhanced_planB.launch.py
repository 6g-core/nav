import os
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    ld = LaunchDescription()
    # The handheld-control deployment is fixed to the current dog/arm host.
    # Do not derive this endpoint from runtime environment variables.
    ld.add_action(DeclareLaunchArgument('arm_base_url', default_value='http://192.168.123.100:18891'))
    # 长按 START 的目标端点不再写死在 launch 里，按优先级解析：
    #   1) ros2 param set /start_button_sender button_testclient_base_url http://...
    #   2) /home/unitree/dog_core_endpoint.json 里的 core_base_url
    #   3) DOG_CORE_BASE_URL 环境变量
    #   4) 本参数（默认空，仅兜底）
    ld.add_action(DeclareLaunchArgument('button_testclient_base_url', default_value=''))

    go2_base_node = Node(
        package='go2_base',
        executable='go2_base',
        name='go2_base',
        output='screen'
    )
    go2_state_node = Node(
        package='simple_controls',
        executable='log_state',
        name='log_state',
        output='screen'
    )

    go2_slam_dir = get_package_share_directory('go2_slam')
    go2_perception_dir = get_package_share_directory('go2_perception')

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(go2_slam_dir, 'launch', 'go2_slamtoolbox.launch.py')
        ])
    )

    pointcloud_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(go2_perception_dir, 'launch', 'go2_pointcloud_process.launch.py')
        ])
    )

    nav_stubbing_enhanced_planB_node = Node(
        package='nav',
        executable='nav_stubbing_enhanced_planB',
        name='nav_stubbing_enhanced_planB',
        output='screen',
    )

    # ========== 新增：手柄监听节点 ==========
    start_button_sender_node = Node(
        package='go2_start_button_sender',
        executable='start_button_node',
        name='start_button_sender',
        output='screen',
        parameters=[{
            'arm_base_url': LaunchConfiguration('arm_base_url'),
            'button_testclient_base_url': LaunchConfiguration('button_testclient_base_url'),
        }],
    )
    # ========================================

    ld.add_action(go2_base_node)
    ld.add_action(go2_state_node)
    # ld.add_action(pointcloud_process_launch)
    # ld.add_action(slam_toolbox_launch)
    ld.add_action(nav_stubbing_enhanced_planB_node)
    ld.add_action(start_button_sender_node)   # ← 注册新手柄节点

    return ld
