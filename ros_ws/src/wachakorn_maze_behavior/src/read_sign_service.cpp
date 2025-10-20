#include "wachakorn_maze_behavior/read_sign_service.hpp"

#include "behaviortree_ros2/plugins.hpp"

ReadSignService::ReadSignService(const std::string& name, const BT::NodeConfig& config, const BT::RosNodeParams& params)
	: RosServiceNode(name, config, params)
{}

BT::PortsList ReadSignService::providedPorts()
{
	return providedBasicPorts({ BT::InputPort<int>("shots"), BT::OutputPort<bool>("stop_sign"),
								BT::OutputPort<int>("facing_change") });
}

bool ReadSignService::setRequest(Request::SharedPtr& request)
{
	auto input_result { getInput<int>("shots") };
	if ( !input_result )
	{
		throw BT::RuntimeError("Error reading port [shots]: ", input_result.error());
	}

	request->shots = static_cast<int64_t>(input_result.value());
	RCLCPP_INFO(logger(), "Setting shots: %ld", request->shots);
	return true;
}

BT::NodeStatus ReadSignService::onResponseReceived(const Response::SharedPtr& response)
{
	RCLCPP_INFO(
		logger(), "[Sign read]: success: %s stop_sign: %s facing_change: %ld", (response->success ? "TRUE" : "FALSE"),
		(response->stop_sign ? "TRUE" : "FALSE"), response->facing_change
	);

	if ( !response->success )
	{
		return BT::NodeStatus::FAILURE;
	}

	setOutput<bool>("stop_sign", response->stop_sign);
	setOutput<int>("facing_change", static_cast<int>(response->facing_change));

	return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ReadSignService::onFailure(BT::ServiceNodeErrorCode error)
{
	RCLCPP_ERROR(logger(), "Error: %d", error);
	return BT::NodeStatus::FAILURE;
}

CreateRosNodePlugin(ReadSignService, "ReadSignService");
