# One traffic cone. The coordinate frame is given by the header of the enclosing ConeArray.

uint8 COLOR_UNKNOWN=0
uint8 COLOR_BLUE=1          # left track boundary
uint8 COLOR_YELLOW=2        # right track boundary
uint8 COLOR_ORANGE=3        # small orange: braking and exit zones
uint8 COLOR_LARGE_ORANGE=4  # start, finish and timing lines

# Centre of the cone base [m].
geometry_msgs/Point position

# 2x2 position covariance in the x-y plane [m^2], row-major: xx, xy, yx, yy.
float32[4] position_covariance

uint8 color

# Confidence in the color label, 0 (guess) to 1 (certain).
float32 color_confidence
