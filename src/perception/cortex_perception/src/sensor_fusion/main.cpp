#include "cortex_perception/sensor_fusion/sensor_fusion_node.hpp"
#include "cortex_utils/run_node.hpp"

int main(int argc, char * argv[])
{
  return cortex_utils::run_node<cortex_perception::sensor_fusion::SensorFusionNode>(argc, argv);
}
