# Gas sensor at the front of the robot (MQ-4: methane, natural gas).
# Not calibrated. It shows where there is gas and whether it gets stronger. NOT a safety instrument.
std_msgs/Header header

uint8 NO_SENSOR = 0
uint8 WARMING = 1       # the first minutes after switching on
uint8 CLEAR = 2
uint8 ALARM = 3         # ppm went above alarm
uint8 state

float32 voltage         # V at the sensor's output, 0 to 5. More gas, more voltage
float32 ratio           # its resistance over that in clean air: 1 in clean air, less with gas. NaN until warm
float32 ppm             # methane, estimated from the typical curve. NaN until warm
float32 alarm           # ppm, the gas.alarm parameter
