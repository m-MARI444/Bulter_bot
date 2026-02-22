import os
import socket
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import LogInfo, ExecuteProcess

def get_local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        # Doesn't have to be reachable
        s.connect(('10.255.255.255', 1))
        ip = s.getsockname()[0]
    except Exception:
        ip = '127.0.0.1'
    finally:
        s.close()
    return ip

def generate_launch_description():
    pkg_butler_mission = get_package_share_directory('butler_bot_mission')
    
    # 1. BT Decision Parser
    bt_node = Node(
        package='butler_bot_mission',
        executable='butler_mission_bt',
        name='butler_mission_bt',
        output='screen',
        parameters=[os.path.join(pkg_butler_mission, 'config', 'waypoints.yaml')]
    )

    # 2. Navigation Execution Manager
    nav_manager_node = Node(
        package='butler_bot_mission',
        executable='butler_nav_manager',
        name='butler_nav_manager',
        output='screen'
    )

    # 3. Rosbridge WebSocket
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090}]
    )
    
    # 4. HTTP Server for the web interface
    web_server_cmd = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', '8000', '--directory', os.path.join(pkg_butler_mission, 'www')],
        output='log'
    )
    
    # Get the local IP address
    ip_address = get_local_ip()
    
    # Create the message to display
    link_msg = (
        f"\n\n"
        f"==============================================================\n"
        f"🌐 ROSBRIDGE WEBSOCKET LINK: ws://{ip_address}:9090 \n"
        f"🌐 WEB APP DASHBOARD LINK: http://{ip_address}:8000 \n\n"
        f"Use the WEB APP link in your phone or PC browser on any\n"
        f"device on the same network to remotely control the robot.\n"
        f"==============================================================\n"
    )
    
    # 5. Print the link to the terminal
    print_link_action = LogInfo(msg=link_msg)

    return LaunchDescription([
        print_link_action,
        bt_node,
        nav_manager_node,
        rosbridge_node,
        web_server_cmd
    ])
