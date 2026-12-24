# Sensor sync marker of a lockstep step. PROVISIONAL. Published by the SIM bridge on
# <ns>/machine_io/sensor_sync after the sensor messages of each lockstep step. ROS does not
# order messages across topics, so a client that needs every sensor message of a step waits
# until it has received `published[i]` messages of sensor_names[i] (cumulative counts in this
# epoch). Standard sensor messages carry no epoch: they belong to the epoch of this marker.
std_msgs/Header header
int64 stamp_ns               # simulation time at the end of the step
uint32 epoch
string[] sensor_names
uint64[] published           # cumulative messages published per sensor in this epoch
