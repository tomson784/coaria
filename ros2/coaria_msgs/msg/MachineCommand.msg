# Machine-level command. PROVISIONAL until agreed with the real-machine
# integrator. Same rules as coaria.core.machine.MachineCommand.

# header.stamp mirrors stamp_ns for ROS tools only. The receiver uses stamp_ns, clock_domain
# and epoch (lossless integer nanoseconds of the observation clock, not host wall time).
std_msgs/Header header

int64 stamp_ns
string clock_domain      # "sim" | "ros" | "replay" | "steady"
uint32 epoch             # reset identifier; commands from another epoch are rejected
uint64 sequence          # strictly increasing per receiver
int64 valid_until_ns     # exclusive expiry, same clock as stamp_ns

string schema_id         # "<machine>/<version>", e.g. "wheel_loader/0.1"
# Input channel names. Empty: `values` is in schema input order and complete.
# Non-empty: same length as `values`, any order; channels not named take their released value.
string[] names
float64[] values         # normalised operator / ECU inputs; out-of-range is rejected, not clamped
