#include <iostream>

#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_ros2/tree_execution_server.hpp"
#include "rclcpp/rclcpp.hpp"

#define UNUSED(x) (void)x

class BTExecutor : public BT::TreeExecutionServer
{
	public:
		BTExecutor(const rclcpp::NodeOptions& options)
			: TreeExecutionServer(options) {};

		void onTreeCreated(BT::Tree& tree) override
		{
			std::cout << "Created tree" << std::endl;
			m_logger_cout = std::make_shared<BT::StdCoutLogger>(tree);

			// auto blackboard = BT::Blackboard::create();
			// blackboard->set("stop_sign", false);  // Initialize the `stop_sign` variable
			// blackboard->set("facing_change", 0);  // Initialize the `facing_change` variable
		}

		std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled) override
		{
			UNUSED(status);
			UNUSED(was_cancelled);

			std::cout << "Done execution - status:" << BT::toStr(status) << std::endl;

			m_logger_cout.reset();
			return std::nullopt;
		}

	private:
		std::shared_ptr<BT::StdCoutLogger> m_logger_cout;
};

int main(int argc, char* argv[])
{
	std::cout << "Hello world!" << std::endl;

	rclcpp::init(argc, argv);

	rclcpp::NodeOptions options;

	auto parameter_overrides = options.parameter_overrides();
	if ( !parameter_overrides.empty() )
	{
		std::cout << "Parameter file path set via NodeOptions:" << std::endl;
		for ( const auto& param : parameter_overrides )
		{
			std::cout << "Parameter: " << param.get_name() << std::endl;
		}
	}
	else
	{
		std::cout << "No parameter file path provided!" << std::endl;
	}

	auto bt_executor = std::make_shared<BTExecutor>(options);

	// TODO: This workaround is for a bug in MultiThreadedExecutor where it can deadlock when spinning without a
	// timeout. Deadlock is caused when Publishers or Subscribers are dynamically removed as the node is spinning.
	rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
	exec.add_node(bt_executor->node());
	exec.spin();
	exec.remove_node(bt_executor->node());

	rclcpp::shutdown();
}
