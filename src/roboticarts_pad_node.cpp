// #include <roboticarts_pad/roboticarts_pad.h>

// int main(int argc, char** argv)
// {
//   ros::init(argc, argv, "roboticarts_pad");
//   ros::NodeHandle n;

//   RoboticartsPad roboticarts_pad(n);
//   roboticarts_pad.run();
// }


#include <rclcpp/rclcpp.hpp>
#include "roboticarts_pad/roboticarts_pad.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

	auto node = std::make_shared<RoboticartsPad>("roboticarts_pad");
	rclcpp::executors::MultiThreadedExecutor executor(
		rclcpp::ExecutorOptions(), 2);
	executor.add_node(node->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}