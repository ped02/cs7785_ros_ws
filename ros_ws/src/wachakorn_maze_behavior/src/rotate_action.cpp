#include "wachakorn_maze_behavior/rotate_action.hpp"

#include "behaviortree_ros2/plugins.hpp"

RotateAction::RotateAction(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params)
	: RosActionNode<MazeRotate>(name, config, params) {};

BT::PortsList RotateAction::providedPorts()
{
	return providedBasicPorts({ BT::InputPort<int>("facing_change") });
}

bool RotateAction::setGoal(RosActionNode::Goal& goal)
{
	auto input_result { getInput<int>("facing_change") };
	if ( !input_result )
	{
		throw BT::RuntimeError("Error reading port [facing_change]: ", input_result.error());
	}

	goal.facing_change = static_cast<int64_t>(input_result.value());
	return true;
}

void RotateAction::onHalt()
{
	RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

BT::NodeStatus RotateAction::onResultReceived(const RosActionNode::WrappedResult& wrapped_result)
{
	RCLCPP_INFO(
		logger(), "%s: onResultReceived. Done = %s", name().c_str(), wrapped_result.result->success ? "true" : "false"
	);

	return wrapped_result.result->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus RotateAction::onFailure(BT::ActionNodeErrorCode error)
{
	RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
	return BT::NodeStatus::FAILURE;
}

CreateRosNodePlugin(RotateAction, "RotateAction");
