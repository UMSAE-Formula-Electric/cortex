#include "cortex_mapping/slam/slam_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_mapping::slam::SlamNode>(argc, argv);
}
