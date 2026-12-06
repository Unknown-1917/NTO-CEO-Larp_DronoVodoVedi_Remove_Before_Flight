# One power-line insulator determined from the drone cameras.
# (ASCII only on purpose: keeps rosidl happy under any locale.)

# Unique tower id (1, 2, 3 ... by distance from the take-off point; constant during the mission)
uint32 tower_id

# Tower base centre in the aruco_map (= map) frame, metres
float64 tower_x
float64 tower_y

# Insulator number seen from the front (blue plate) side:
# 1 - top right, 2 - top left, 3 - bottom left, 4 - bottom right
uint8 number

# Colour: "black" | "brown" | "red"
string color

# State: "serviceable" (black) | "worn" (brown) | "defective" (red)
string state
# Same in Russian (UTF-8 string value at runtime)
string state_ru

# How many times it was observed, and the share of votes for the chosen colour (0..1)
uint32 observations
float32 confidence
