# One DDS sample is one complete four-camera unit. A DDS reader can lose this
# whole sample, but it can never receive only a subset of the four cameras.

uint8 SYNC_STATE_UNSYNCED=0
uint8 SYNC_STATE_PPS_LOCKED_SIMULATED=1
uint8 SYNC_STATE_UTC_LOCKED=2
uint8 SYNC_STATE_HOLDOVER=3
uint8 SYNC_STATE_INVALID=4
uint8 SYNC_STATE_BOARD_CLOCK=5

uint8 CLOCK_DOMAIN_UNKNOWN=0
uint8 CLOCK_DOMAIN_BOARD_MONOTONIC_RAW=1
uint8 CLOCK_DOMAIN_BOARD_MONOTONIC=2
uint8 CLOCK_DOMAIN_BOARD_REALTIME=3
uint8 CLOCK_DOMAIN_SENSOR_HARDWARE=4
uint8 CLOCK_DOMAIN_GNSS_UTC=5
uint8 CLOCK_DOMAIN_PTP=6

uint8 DEVICE_TIME_SOURCE_UNKNOWN=0
uint8 DEVICE_TIME_SOURCE_MCU=1
uint8 DEVICE_TIME_SOURCE_GNSS=2
uint8 DEVICE_TIME_SOURCE_PTP=3
uint8 DEVICE_TIME_SOURCE_SYSTEM_CLOCK=4
uint8 DEVICE_TIME_SOURCE_EXTERNAL_PPS_UART=5

uint8 SELECTED_TIME_SOURCE_HOST_FALLBACK=0
uint8 SELECTED_TIME_SOURCE_DEVICE_SYNC=1
uint8 SELECTED_TIME_SOURCE_BOARD_CLOCK=2
uint8 SELECTED_TIME_SOURCE_HOST_MAPPED=3

std_msgs/Header header
uint64 group_sequence
uint64 boot_id
uint8[16] session_id

uint8 sync_state
uint8 clock_domain
uint8 device_time_source
uint8 selected_time_source
uint64 sync_generation
uint32 sync_age_ms
uint64 estimated_error_ns
bool absolute_time_valid
bool sensor_time_mapping_valid

uint64[4] raw_timestamp_ns
uint64[4] synchronized_timestamp_ns
# SC132GS register-derived exposure duration. A true valid flag means the
# register snapshot decoded successfully; it does not prove exact per-frame
# association or calibrated exposure-start timing.
uint32[4] exposure_duration_us
bool[4] exposure_duration_valid
orbvi_usb_msgs/ImageFrame[4] frames
