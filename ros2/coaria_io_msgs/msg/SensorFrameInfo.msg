# Per-frame metadata of a large sensor message (camera image). PROVISIONAL.
# Published by the SIM bridge on <ns>/sensors/camera/<cam>/frame_info right after the image of
# the same frame, with the same header. Standard sensor messages (sensor_msgs/Image) carry no
# epoch or sequence: this message does.
std_msgs/Header header       # same stamp / frame_id as the image
string sensor                # e.g. camera_ego
uint32 epoch                 # simulation epoch of the acquisition
uint64 sequence              # per-sensor frame number in this epoch, from 0 (gaps = frames lost)
int64 stamp_ns               # acquisition time (simulation clock), = header.stamp
