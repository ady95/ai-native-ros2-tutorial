# 로봇 상태 요약 (07-3 예제)
uint8 MODE_IDLE=0
uint8 MODE_MOVING=1
uint8 MODE_ERROR=2

std_msgs/Header header
string robot_name
uint8 mode
float32 battery_percent        # 0~100
float32[] joint_temperatures   # 관절 수만큼, 섭씨
