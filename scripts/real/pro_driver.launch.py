# LIMO Pro 드라이버 (로봇 호스트에서 실행, 로봇 파일은 건드리지 않음)
# 조교 wego/teleop_launch.py 가 범용 limo_base 를 띄우면 Ackermann 모드에서 odom 이 안 나온다
# ("Invalid motion mode" 50 Hz 반복, 2026-12-02). → Ackermann 전용 limo_ackerman_base 로 같은 구성을 띄운다(카메라 제외).
#   export ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash
#   ros2 launch ~/Documents/limo-roboracer/scripts/real/pro_driver.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def inc(pkg, f):
    return IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare(pkg), 'launch', f]))


def generate_launch_description():
    return LaunchDescription([
        inc('limo_description', 'load_urdf.launch.py'),
        inc('limo_base', 'limo_base_ackerman.launch.py'),
        inc('ydlidar_ros2_driver', 'ydlidar.launch.py'),
        inc('robot_localization', 'limo_ekf_launch.py'),
    ])
