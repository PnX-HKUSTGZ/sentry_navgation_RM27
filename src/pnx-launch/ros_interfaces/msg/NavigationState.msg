# Durable observation from one state owner. Stamp is the ROS time of the change.
std_msgs/Header header
string previous
string state
string reason
uint64 sequence
# MINCO goal session associated with this event (0 when inapplicable).
uint64 session
