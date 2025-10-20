#pragma once

#include "behaviortree_ros2/bt_topic_sub_node.hpp"
#include "rclcpp/node.hpp"
#include "std_msgs/msg/bool.hpp"

class WallInFrontCondition : public BT::RosTopicSubNode<std_msgs::msg::Bool>
{
	public:
		WallInFrontCondition(
			const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& ros_params
		);

		BT::NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Bool>& latest_message) override;

		bool latchLastMessage() const override;
};
