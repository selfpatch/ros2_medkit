# What the inspection found in one image. The header is the one of the image.
std_msgs/Header header
string run_id
uint16 row
uint16 number           # 1 is the first image of the mission
float32 dirt            # share of the panel area that is dirty, 0 to 1
bool dirty
