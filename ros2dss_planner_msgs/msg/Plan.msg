# Each robot performs its steps in this order, then repeats its loop steps
PlanStep[] steps
float64 makespan         # End of the first lap, if there is a loop
float64 period           # Mean duration of a lap of the slowest robot (s), 0 without loop
