uint32 id                # Index of the step in the plan (a predecessor always has a smaller id)
string transition
string[] robots          # Several robots: synchronisation, performed together
float64 start            # Earliest start (s)
float64 duration         # Expected duration (s)
uint32[] predecessors    # Steps that must be completed before (in the first lap)
bool loop                # Repeated forever, once the steps of the robot that are not in the loop are completed
