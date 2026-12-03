uint8 DOMAIN_UNKNOWN=0
uint8 DOMAIN_ORBVI_CAMERA=1
uint8 DOMAIN_ORBVI_IMU_IIO=2
uint8 DOMAIN_ORBVI_IMU_SENSOR_TICKS=3
uint8 DOMAIN_BOARD_MONOTONIC=4
uint8 DOMAIN_BOARD_REALTIME=5
uint8 DOMAIN_HOST_MONOTONIC=6
uint8 DOMAIN_HOST_REALTIME=7
uint8 DOMAIN_GNSS_UTC=8
uint8 DOMAIN_LIVOX_DEVICE=9 # Reserved historical wire tag
uint8 DOMAIN_LIVOX_PTP=10 # Reserved historical wire tag

string source_id
uint8 source_domain
uint8 target_domain
uint64 session_id
uint64 sequence
int64 source_time_ns
int64 target_time_ns
# CLOCK_MONOTONIC of the process hosting orbvi_time_sync_node. Remote
# observers must re-stamp this field at the host bridge; their original sensor
# or board sample time belongs in source_time_ns.
int64 receive_monotonic_ns
int64 uncertainty_ns
bool target_is_absolute
bool reset
