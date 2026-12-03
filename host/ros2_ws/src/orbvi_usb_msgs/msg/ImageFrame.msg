# NV12 data is Y rows followed by interleaved UV rows. Strides include padding.
std_msgs/Header header
uint32 camera_id
uint32 width
uint32 height
string encoding
uint32 stride_y
uint32 stride_uv
uint8[] data
