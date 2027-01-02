std_msgs/Header header
string run_id
string route
string phase            # idle, driving, inspecting, returning, done, aborted or canceled
uint16 row              # 0 when the robot is not in a row
uint16 images_done
uint16 images_planned
uint16[] rows_done
string abort_reason     # empty, NO_IMAGES, NO_PROGRESS or NAVIGATION. Set before the way home
Problem[] not_ready     # why a mission cannot start now
