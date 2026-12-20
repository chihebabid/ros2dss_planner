string transition
uint32 target            # Entry reached
float64 delay            # Shortest time before the robot is ready to fire it (s)
float64 accepting_delay  # The same, progressing towards its LTL goal on the way; inf if it cannot
