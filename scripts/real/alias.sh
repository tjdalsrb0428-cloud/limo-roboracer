# 로봇 호스트용 짧은 명령. 로봇 설정(~/.bashrc)은 건드리지 않고 이 창에서만 유효:
#   source ~/Documents/limo-roboracer/scripts/real/alias.sh
C=~/Documents/limo-roboracer
alias driver='export ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash; ros2 launch '$C'/scripts/real/pro_driver.launch.py'   # 드라이버
alias limo-enter='sudo docker exec -it limo_race bash'          # 컨테이너 들어가기
alias reset='bash '$C'/scripts/real/setup.sh limo_pro'     # 컨테이너 셋업 (다시 실행용)
alias clean='bash '$C'/scripts/real/teardown.sh'            # 정리 (마지막)
echo "driver=드라이버  limo-enter=컨테이너  reset=셋업 다시  clean=정리"
