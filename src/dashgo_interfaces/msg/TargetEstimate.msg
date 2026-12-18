# Bearing of the tracked target seen from the head, estimated by a Kalman filter (Project 3).
# Angles are in the head_base frame: pan about +z (left positive), tilt about +y (down positive).
std_msgs/Header header      # stamp: the instant the estimate refers to
bool valid                  # false until the filter has been initialised
float64 pan                 # [rad]
float64 pan_rate            # [rad/s]
float64 tilt                # [rad]
float64 tilt_rate           # [rad/s]
float64[16] covariance      # row-major 4x4 over [pan, pan_rate, tilt, tilt_rate]
float64 nis                 # normalised innovation squared of the last update (2 dof: mean 2)
