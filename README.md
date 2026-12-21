# Motor Monitor · ROS 2 Jazzy

ID 10~22의 명령과 모터 상태를 비교한다. 모니터는 포트를 열거나 모터 명령을 발행하지 않는다.
python3-pyqt5, rclpy 및 MotorTelemetry가 포함된 dynamixel_hardware_msgs가 필요하다.

## 실행

각 터미널에서 source /opt/ros/jazzy/setup.bash 및 source ~/colcon_ws/install/setup.bash 실행.
ROS_DOMAIN_ID는 보행 노드와 일치시킨다.

- 가상 데이터만 보기 `ros2 run motor_monitor motor_monitor --demo`
- 실측 GUI `ros2 run motor_monitor motor_monitor`
- 하드웨어 실행은 기존 드라이버를 중복으로 띄우지 말고 기존 실행 명령을 다음으로 대체한다.
  `ros2 launch dynamixel_hardware_interface dynamixel_hardware.launch.py status_every:=4`

드라이버 실행 시 모터가 활성화될 수 있다. 전압 오류를 점검하고 로봇을 기계적으로 지지한 후 진행한다.
status_every 기본 0은 주기 읽기 끔. 4는 100 Hz에서 약 25 Hz다. /motor_status와 /motor_telemetry를 함께 발행한다.
같은 포트에서 명령 전송 후 동기 읽기를 수행하므로 한 주기가 길어질 수 있다.
시간 초과 경고, 통신 실패 또는 전압 오류가 있으면 보행 시험을 중단한다.
상태 갱신으로 기존 오류 검사에 최신 값이 반영되며 차단 오류가 있는 모터는 다음 명령 전송에서 제외될 수 있다.
입력 전압 단독 오류를 무시하는 기존 제어 정책은 그대로다.

## 기록과 해석

CSV 기록 시작 → 극값 초기화 → 관측 → 정지 후 여유를 두고 기록 종료.
~/motor_monitor_logs/ 아래 live_ 또는 demo_ 파일이 생성된다. 정지 시점은 자동 판정하지 않는다.
명령은 /dynamixel_control 배열 순서가 10~22일 때만 올바르게 매핑된다.
발행자 확인은 ros2 topic info /dynamixel_control -v 사용. 상태는 /motor_telemetry의 ID를 사용한다.
0.5초간 수신이 없으면 실시간 값을 숨긴다. 그래프는 최근 5초, 각 행별 독립 축척이다.

CSV는 이벤트마다 ID별 한 줄이다. source가 command인 행은 명령 및 샘플 간 변화, motor인 행은 실측이다.
unix_s와 monotonic_ns는 GUI 수신 처리 시각, read_ros_ns는 하드웨어 노드의 읽기 완료 직후 ROS 시각이다.
빈 칸은 해당 이벤트에서 측정하지 않은 항목이다. 전류 미지원 모델은 NaN이다.
error_deg는 내부 목표에서 실제 각도를 뺀 값이다. error_status는 10진수 오류 비트이며 GUI는 16진수다.
MX-64(2.0)는 부호 있는 원시값 × 3.36 mA로 변환한다. 최대 전류는 절댓값 기준이다.
5도는 임시 명령 변화 표시 기준이다. 패킷 유실, 처리 지연, 샘플 간격에 따라 순간 피크를 놓칠 수 있다.
