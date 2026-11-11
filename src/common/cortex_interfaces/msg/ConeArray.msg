# A set of cones expressed in one coordinate frame.
#
#   /perception/cones   cones seen in the latest sensor frame   (header.frame_id = base_link)
#   /slam/map/local     map cones around the car                (header.frame_id = base_link)
#   /slam/map/global    every cone mapped so far                (header.frame_id = map)

std_msgs/Header header
Cone[] cones
