#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rise_motion/ec_manager.hpp>
#include <rise_motion_messages/msg/motor_positions.hpp>
#include <rise_motion_messages/srv/enable_ethercat_srv.hpp>
#include <rise_motion_messages/srv/sdo_read_srv.hpp>
#include <rise_motion_messages/srv/sdo_write_srv.hpp>
#include <thread>
#include <rise_motion/node_fsm.hpp>
#include <rise_motion_messages/msg/state_current_msg.hpp>
#include <mutex>
#include <std_srvs/srv/set_bool.hpp>
#include <rise_motion_messages/srv/switch_mode_of_operation_srv.hpp>
#include <std_srvs/srv/trigger.hpp>

class EthercatNode : public rclcpp::Node {
public:
  explicit EthercatNode(ECManager& ec_manager);
  ~EthercatNode();

private:
  ECManager& ec_manager_;
  std::unique_ptr<std::thread> ec_thread_;
  bool ethercat_enabled_{false};
  StateMachine fsm_;
  std::mutex state_mutex_;

  rclcpp::Publisher<rise_motion_messages::msg::StateCurrentMsg>::SharedPtr state_publisher_;
  rclcpp::Subscription<rise_motion_messages::msg::MotorPositions>::SharedPtr cmd_sub_;
  rclcpp::Publisher<rise_motion_messages::msg::MotorPositions>::SharedPtr feedback_pub_;
  rclcpp::TimerBase::SharedPtr feedback_timer_;
  rclcpp::Service<rise_motion_messages::srv::EnableEthercatSrv>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_motion_srv_;
  rclcpp::Service<rise_motion_messages::srv::SwitchModeOfOperationSrv>::SharedPtr switch_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr request_initialized_srv_;
  rclcpp::Service<rise_motion_messages::srv::SDOReadSrv>::SharedPtr sdo_read_srv_;
  rclcpp::Service<rise_motion_messages::srv::SDOWriteSrv>::SharedPtr sdo_write_srv_;

  void transition_state(StateMachine::Event event);
  void commandCallback(const rise_motion_messages::msg::MotorPositions::SharedPtr msg);
  void publishFeedback();
  void enableServiceCallback(
    const std::shared_ptr<rise_motion_messages::srv::EnableEthercatSrv::Request> request,
    std::shared_ptr<rise_motion_messages::srv::EnableEthercatSrv::Response> response);
  void enableMotionServiceCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void switchModeServiceCallback(
    const std::shared_ptr<rise_motion_messages::srv::SwitchModeOfOperationSrv::Request> request,
    std::shared_ptr<rise_motion_messages::srv::SwitchModeOfOperationSrv::Response> response);
  void requestInitializedServiceCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void sdoReadServiceCallback(
      const std::shared_ptr<rise_motion_messages::srv::SDOReadSrv::Request>
	  request,
      std::shared_ptr<rise_motion_messages::srv::SDOReadSrv::Response>
	  response);
  void sdoWriteServiceCallback(
      const std::shared_ptr<rise_motion_messages::srv::SDOWriteSrv::Request>
	  request,
      std::shared_ptr<rise_motion_messages::srv::SDOWriteSrv::Response>
	  response);
};
