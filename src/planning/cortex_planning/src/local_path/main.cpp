#include "cortex_planning/local_path/local_path_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_planning::local_path::LocalPathNode>(argc, argv);
}
