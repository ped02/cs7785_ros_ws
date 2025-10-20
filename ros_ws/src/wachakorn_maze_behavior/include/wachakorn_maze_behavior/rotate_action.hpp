#pragma once

#include "behaviortree_ros2/bt_action_node.hpp"
#include "robot_interfaces/action/maze_rotate.hpp"

using MazeRotate = robot_interfaces::action::MazeRotate;

class RotateAction : public BT::RosActionNode<MazeRotate>
{
	public:
		RotateAction(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params);

		static BT::PortsList providedPorts();

		bool setGoal(RosActionNode::Goal& goal) override;

		void onHalt() override;

		BT::NodeStatus onResultReceived(const RosActionNode::WrappedResult& wrapped_result) override;

		BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};
