# Header stamp is the scheduled execution epoch, not the planning request time.
std_msgs/Header header
uint32 trajectory_id
# Immediate cancel/controlled stop. On stop=true, points may be empty.
bool stop
# If true the terminal state is stationary and can be held after trajectory end.
# Otherwise a successor must arrive; the controller brakes if the trajectory expires.
bool stop_at_end
bw_interface/TimedTrajectoryPoint[] points
