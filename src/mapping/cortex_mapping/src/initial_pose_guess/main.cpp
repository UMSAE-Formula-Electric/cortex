#include "cortex_mapping/initial_pose_guess/initial_pose_guess_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_mapping::initial_pose_guess::InitialPoseGuessNode>(
    argc, argv);
}
