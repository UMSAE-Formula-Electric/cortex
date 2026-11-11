#include "cortex_control/mpc/mpc_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_control::mpc::MpcNode>(argc, argv);
}
