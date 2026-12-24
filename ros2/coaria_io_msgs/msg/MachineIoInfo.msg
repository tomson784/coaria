# Latched description of the machine I/O contract in force (docs/machine_io.md).
# PROVISIONAL. Published once by the SIM bridge on <ns>/machine_io/info (transient local,
# depth 1). Consumers compare profile_sha256 / suite_sha256 with the files they loaded and
# refuse to work on a mismatch.
# Without a profile (a site machine's sensor suite on joint-level commands,
# docs/machine_io.md §4.8): profile_id / profile_sha256 / profile_kind are
# empty, command_hz and ttl_ns are 0 (no profile period / TTL: each command's own stamp and
# valid-until apply), and raw_* describe the schema of <ns>/command (the
# joint converter's, e.g. the sample skid-steer drive); suite_* and sensor_* as with a profile.
std_msgs/Header header
string interface_version     # coaria.core.contracts.INTERFACE_VERSION
string profile_id            # "<id>/<version>" == RAW schema id of <ns>/command; "" = no profile
string profile_sha256
string profile_kind          # ecu | joint_rate | cab_lever | canonical
string suite_id              # "<id>/<version>"
string suite_sha256
float64 datum_lat_deg        # geodetic coordinates of the map ENU origin of the suite
float64 datum_lon_deg
float64 datum_alt_m
uint32 command_hz            # RAW command period = 1 / command_hz (simulation time); 0 = no profile
int64 ttl_ns                 # RAW command validity after its stamp; 0 = no profile
string[] raw_names           # RAW input channels, value order of <ns>/command (no profile: the
                             # converter's command schema)
string[] raw_units
float64[] raw_lo
float64[] raw_hi
float64[] raw_neutral
float64[] raw_fallback       # applied by the simulation on expiry
string[] raw_output_names    # values of <ns>/feedback (may be empty)
string[] sensor_names        # produced sensors of the suite (declared-only types excluded)
string[] sensor_types
string[] sensor_topics
