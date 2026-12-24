# Machine-level feedback. PROVISIONAL. Only quantities the real machine
# can report; no ground truth.

std_msgs/Header header   # header.stamp mirrors stamp_ns for ROS tools

int64 stamp_ns           # observation time (simulation clock for the SIM bridge)
string clock_domain
uint32 epoch

string schema_id
string[] names           # output channel names, schema order
float64[] values

uint8 COMMAND_NO_COMMAND=0
uint8 COMMAND_ACTIVE=1
uint8 COMMAND_EXPIRED=2  # fallback inputs applied (simulation convention)
uint8 command_state

int64 last_sequence      # last accepted command sequence (-1: none)
float64[] applied_inputs # inputs in effect (command or fallback), schema input order

# Bridge counters since start (diagnostics).
uint64 commands_received
uint64 commands_rejected     # failed conversion or validation (schema, range, clock, expiry, sequence)
uint64 commands_overwritten  # realtime mode only: replaced in the latest-wins buffer before use
string last_reject_reason
