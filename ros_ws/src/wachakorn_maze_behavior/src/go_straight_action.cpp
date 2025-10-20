#include "wachakorn_maze_behavior/go_straight_action.hpp"

#include "behaviortree_ros2/plugins.hpp"

GoStraightAction::GoStraightAction(
	const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params
)
	: RosActionNode<MazeForward>(name, config, params) {};

bool GoStraightAction::setGoal(RosActionNode::Goal& goal)
{
	goal.blocks = 1;
	return true;
}

void GoStraightAction::onHalt()
{
	RCLCPP_INFO(logger(), "%s: onHalt", name().c_str());
}

BT::NodeStatus GoStraightAction::onResultReceived(const RosActionNode::WrappedResult& wrapped_result)
{
	RCLCPP_INFO(
		logger(), "%s: onResultReceived. Done = %s", name().c_str(), wrapped_result.result->success ? "true" : "false"
	);

	return wrapped_result.result->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus GoStraightAction::onFailure(BT::ActionNodeErrorCode error)
{
	RCLCPP_ERROR(logger(), "%s: onFailure with error: %s", name().c_str(), toStr(error));
	return BT::NodeStatus::FAILURE;
}

CreateRosNodePlugin(GoStraightAction, "GoStraightAction");
