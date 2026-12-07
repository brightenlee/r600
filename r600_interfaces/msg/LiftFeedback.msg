builtin_interfaces/Time stamp

uint8 STOPPED=0
uint8 MOVING_UP=1
uint8 MOVING_DOWN=2

uint8 motion

bool lower_limit  # true while the lower limit sensor sees the lift
bool upper_limit  # true while the upper limit sensor sees the lift

bool operation_enabled
bool fault

uint16 error           # drive alarms
uint16 extended_error  # further alarms, flagged by bit 0 of error

int32 position  # inc of the motor encoder

uint8 overload_level  # percent of the motor overload budget, alarms at 100

bool estop   # true while the emergency stop is pressed
bool loaded  # true if the lift is carrying a load, false if not
