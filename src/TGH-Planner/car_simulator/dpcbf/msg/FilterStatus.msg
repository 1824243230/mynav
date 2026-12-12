# Published for each nominal command and on a command timeout.
std_msgs/Header header
bool active
bool feasible
bool braking
string reason
# Weighted squared intervention relative to the bounded nominal command.
float64 cost
# DPCBF derivative margins (m/s^2), NOT physical distances.
# Empty snapshots give +inf, unavailable diagnostics give NaN.
float64 margin
float64 budget_margin
float64 applied_margin
float64 min_h
float64 min_clearance
# Executed steering (rad), acceleration (m/s^2) and yaw rate (rad/s).
float64 steering
float64 acceleration
float64 yaw_rate
