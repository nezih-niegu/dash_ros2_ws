# Timing statistics of a control loop over a window (Project 4).
std_msgs/Header header
string loop                 # which loop
float64 period_nominal      # [s]
float64 period_mean         # [s] measured between callbacks
float64 period_std          # [s] jitter
float64 period_max          # [s]
float64 latency_mean        # [s] now - stamp of the measurement used
float64 latency_max         # [s]
uint32 samples
