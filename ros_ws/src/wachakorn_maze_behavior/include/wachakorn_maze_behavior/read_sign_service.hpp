#pragma once

#include "behaviortree_ros2/bt_service_node.hpp"
#include "robot_interfaces/srv/maze_read_sign.hpp"

using MazeReadSign = robot_interfaces::srv::MazeReadSign;

class ReadSignService : public BT::RosServiceNode<MazeReadSign>
{
	public:
		ReadSignService(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params);

		static BT::PortsList providedPorts();

		bool setRequest(Request::SharedPtr& request) override;

		BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override;

		virtual BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};
