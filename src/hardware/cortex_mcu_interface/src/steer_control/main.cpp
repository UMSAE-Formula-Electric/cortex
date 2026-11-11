#include "cortex_mcu_interface/steer_control/steer_control_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_mcu_interface::steer_control::SteerControlNode>(argc, argv);
}
