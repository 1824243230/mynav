# Predicted world-frame states at header.stamp + k * step seconds.
std_msgs/Header header
float64 step
# Number of obstacles per time slice, in the same order as /dynamic/obstacles.
uint32 count
# Time-major layout. Obstacle i at step k is samples[k * count + i].
Obstacle[] samples
