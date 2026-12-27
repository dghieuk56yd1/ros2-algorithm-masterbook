# Is the robot fit to drive? Sent once a second, and at once when the level changes.
uint8 OK=0
uint8 SLOW=1          # may drive, but slowly
uint8 STOP=2          # must not drive

std_msgs/Header header
uint8 level           # one of the constants above
float32 speed_limit   # m/s, 0 when level is STOP
string[] reasons      # empty when level is OK
