# Durations in seconds; inf: impossible
float64 stop             # Before the robot can stop, its goal being fulfilled
float64 loop_delay       # If it cannot stop: before its shortest local loop fulfilling its goal
float64 loop_period      # Duration of this loop
bool exact               # All its local loops have been considered
TimedFiring[] firings
