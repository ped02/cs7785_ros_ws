#include "wachakorn_maze_behavior/wall_in_front_condition.hpp"

#include "behaviortree_ros2/plugins.hpp"

WallInFrontCondition::WallInFrontCondition(
	const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& ros_params
)
	: RosTopicSubNode(name, config, ros_params) {};

BT::NodeStatus WallInFrontCondition::onTick(const std::shared_ptr<std_msgs::msg::Bool>& latest_message)
{
	if ( latest_message )
	{
		bool is_wall_in_front { latest_message->data };
		RCLCPP_INFO(logger(), "[%s] IsWallInFront: %s", name().c_str(), (is_wall_in_front ? "TRUE" : "FALSE"));

		return is_wall_in_front ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
	}

	RCLCPP_INFO(logger(), "[%s] No message received", name().c_str());

	return BT::NodeStatus::FAILURE;
}

bool WallInFrontCondition::latchLastMessage() const
{
	return true;
}

CreateRosNodePlugin(WallInFrontCondition, "WallInFrontCondition");
