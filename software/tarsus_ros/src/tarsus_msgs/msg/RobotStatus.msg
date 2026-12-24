std_msgs/Header header

uint8 DISARMED = 0  # servos off
uint8 SEATED = 1
uint8 RISING = 2
uint8 STANDING = 3
uint8 WALKING = 4
uint8 SITTING = 5
uint8 FAULT = 6     # needs clear_fault
uint8 mode

uint8 NOBODY = 0
uint8 ROS = 1
uint8 APP = 2
uint8 owner

uint32 FAULT_TILT = 1
uint32 FAULT_SERVO_BUS = 2
uint32 FAULT_IMU = 4
uint32 FAULT_BATTERY_LOW = 8
uint32 FAULT_BATTERY_CRITICAL = 16
uint32 FAULT_VISION = 32
uint32 faults

string stop_reason          # why the robot last stopped by itself or was stopped

uint8 gait                  # as in BodyCommand
float32 vx                  # m/s, commanded after all limits, not measured
float32 vy
float32 wz
float32 height              # m
float32 roll                # rad, from the IMU
float32 pitch
float32 battery_voltage     # V
float32 obstacle_distance   # m, NaN if nothing is seen

bool command_limited        # part of the last command was out of range and was reduced
bool gait_rejected          # the last gait would leave the robot unsupported and was refused
bool forward_blocked        # obstacle, or no vision
bool stabilise_enabled
bool vision_ok
bool clock_synchronised     # false: time stamps count from boot

uint32 servo_errors         # failed servo bus writes since boot
uint32 ik_errors            # control steps where a pose had to be held

string emote                # the one playing, empty if none
