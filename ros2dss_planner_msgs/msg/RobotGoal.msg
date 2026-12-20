uint8 FINAL=0            # Condition on the last marking of the robot, e.g. "delivered >= 1 && (at_dock || at_base)"
uint8 LTL=1              # LTL formula (without X) on its behaviour, e.g. "G F at_shelf && G !at_point_b"
string robot
uint8 type
string condition
bool keep_moving         # The robot must not stop forever (LTL only): standing at a place is not patrolling it
