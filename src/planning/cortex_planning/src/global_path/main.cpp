#include "cortex_planning/global_path/global_path_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_planning::global_path::GlobalPathNode>(argc, argv);
}
