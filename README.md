# motor_monitor

ROS 2 Jazzy, python3-pyqt5, 프로젝트의 dynamixel_hardware_msgs 필요.
패키지를 워크스페이스 src에 두고 아래 명령을 실행한다.

```bash
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to motor_monitor
source install/setup.bash
ros2 run motor_monitor motor_monitor --demo
```

실제 측정은 --demo를 빼고 실행한다. 보행 노드와 같은 ROS_DOMAIN_ID를 사용한다.
ros2 topic info /dynamixel_control -v 로 발행 노드를 확인한다.
ik_walk의 명령 배열이 ID 10~22 순서일 때만 ID 표시가 맞는다.
실측 위치나 전류를 읽지 않는다. 데모는 ROS 통신 없이 ID 14의 변화를 생성한다.

정지 중 CSV 기록 시작 → 최대값 초기화 → 보행 시작과 종료 → 기록 종료.
~/motor_monitor_logs/ 아래 live_ 또는 demo_ CSV가 저장된다.
unix_s는 수신 처리 시각, dt_ms는 이전 콜백과의 시간 차이다.
첫 샘플은 비교 대상이 없어 변화량과 간격을 0으로 표시한다.
5도는 임시 표시 기준이다. 긴 간격 또는 메시지 유실도 큰 변화로 보일 수 있다.
그래프는 행마다 세로 축이 다르므로 크기는 최대 변화량 열로 비교한다.
