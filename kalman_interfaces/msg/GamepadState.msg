# gamepad read by kalman_input

uint8 MODE_NONE = 0
uint8 MODE_WHEELS = 1
uint8 MODE_ARM = 2
uint8 MODE_DRILL = 3

string id # joystick device in /dev/input, e.g. js0
uint8 mode
# remember to add new modes in gamepads.ts
