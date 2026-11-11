#include "cortex_rslidar/rslidar_driver/rslidar_driver_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_rslidar::rslidar_driver::RslidarDriverNode>(argc, argv);
}
