#include "cortex_lucid_camera/camera_driver/camera_driver_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_lucid_camera::camera_driver::CameraDriverNode>(argc, argv);
}
