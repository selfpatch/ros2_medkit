# Counters of the camera driver since its start.
std_msgs/Header header
bool connected          # the cable has a link
uint32 images_delivered
uint32 images_dropped   # images that were lost, stayed incomplete or found no free buffer
uint32 packets_resent   # lost packets that arrived after the driver asked for them again
