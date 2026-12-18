# Capstone (P8): position of a static object on the floor, estimated in a world-fixed frame.
std_msgs/Header header        # frame_id: odom; stamp: capture time of the last update
bool valid
float64 x                     # [m]
float64 y                     # [m]
float64[4] covariance         # row-major 2x2 over [x, y]
float64 range                 # [m] horizontal distance camera -> object at the last update
float64 bearing               # [rad] bearing in base_link at the last update
uint32 updates
