# What the body should do. The robot works out the joints, and limits anything it cannot do safely.
# Frame: +X forward, +Y left, +Z up.
# Send at 20 to 50 Hz. The robot stops and sits if commands stop.
# NaN in any field except the three speeds means "use the robot's parameter".

uint8 DEFAULT = 0   # the gait.type parameter
uint8 TRIPOD = 1
uint8 RIPPLE = 2
uint8 WAVE = 3
uint8 CUSTOM = 4    # uses the phase field

float32 vx          # m/s
float32 vy          # m/s
float32 wz          # rad/s, positive turns left

float32 height      # m, body frame above the floor
float32 roll        # rad
float32 pitch       # rad

uint8 gait
float32 step_height # m, at most 0.05, and that only with the body high
float32 period      # s for one gait cycle
float32 duty        # share of the cycle a foot is on the ground, 0 to 1
float32[6] phase    # when each leg starts its cycle, 0 to 1. Order: rf rm rr lf lm lr
