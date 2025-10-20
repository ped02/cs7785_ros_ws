#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "robot_interfaces/action/maze_forward.hpp"

using MazeForward = robot_interfaces::action::MazeForward;

class GoStraightAction : public BT::RosActionNode<MazeForward>
{
	public:
		GoStraightAction(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params);

		bool setGoal(RosActionNode::Goal& goal) override;

		void onHalt() override;

		BT::NodeStatus onResultReceived(const RosActionNode::WrappedResult& wrapped_result) override;

		BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};
