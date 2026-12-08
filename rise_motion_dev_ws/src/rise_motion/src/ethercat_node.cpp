#include <cstdlib>
#include <functional>
#include <rclcpp/logging.hpp>
#include <rise_motion/ethercat_node.hpp>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

EthercatNode::EthercatNode(ECManager &ec_manager)
    : Node("ethercat_node"), ec_manager_(ec_manager) {

  ec_manager_.set_state_callback([this](ECManager::StateEvent event) {
      switch (event) {
          case ECManager::StateEvent::Initialized:
              transition_state(StateMachine::Event::ToInitialized);
              break;

          case ECManager::StateEvent::Calibrating:
              transition_state(StateMachine::Event::ToCalibrating);
              break;

          case ECManager::StateEvent::MotionEnabled:
              transition_state(StateMachine::Event::ToOperational);
              break;

          case ECManager::StateEvent::MotionDisabled:
              transition_state(StateMachine::Event::ToInitialized);
              break;

          case ECManager::StateEvent::Error:
              transition_state(StateMachine::Event::ToError);
              break;
      }
  });

  state_publisher_ = create_publisher<rise_motion_messages::msg::StateCurrentMsg>(
      "rise_motion_state_changes", rclcpp::QoS(1).reliable().transient_local());

  cmd_sub_ = create_subscription<rise_motion_messages::msg::MotorPositions>(
      "motor_commands", 10,
      std::bind(&EthercatNode::commandCallback, this, _1));

  feedback_pub_ = create_publisher<rise_motion_messages::msg::MotorPositions>(
      "motor_feedback", 10);

  feedback_timer_ =
      create_wall_timer(std::chrono::milliseconds(10),
			std::bind(&EthercatNode::publishFeedback, this));

  enable_srv_ = create_service<rise_motion_messages::srv::EnableEthercatSrv>(
      "enable_ethercat",
      std::bind(&EthercatNode::enableServiceCallback, this, _1, _2));

  switch_mode_srv_ = create_service<rise_motion_messages::srv::SwitchModeOfOperationSrv>(
      "switch_mode",
      std::bind(&EthercatNode::switchModeServiceCallback, this, _1, _2));

  request_initialized_srv_ = create_service<std_srvs::srv::Trigger>(
      "request_initialized",
      std::bind(&EthercatNode::requestInitializedServiceCallback, this, _1, _2));

  enable_motion_srv_ = create_service<std_srvs::srv::SetBool>(
      "enable_motion",
      std::bind(&EthercatNode::enableMotionServiceCallback, this, _1, _2));

  sdo_read_srv_ = create_service<rise_motion_messages::srv::SDOReadSrv>(
      "sdo_read",
      std::bind(&EthercatNode::sdoReadServiceCallback, this, _1, _2));

  sdo_write_srv_ = create_service<rise_motion_messages::srv::SDOWriteSrv>(
      "sdo_write",
      std::bind(&EthercatNode::sdoWriteServiceCallback, this, _1, _2));

  RCLCPP_INFO(get_logger(), "EtherCAT node initialized");
}

EthercatNode::~EthercatNode() {
  if (ethercat_enabled_) {
    ec_manager_.stop();
    if (ec_thread_ && ec_thread_->joinable()) {
      ec_thread_->join();
    }
  }
}

void EthercatNode::transition_state(StateMachine::Event event) {
  std::lock_guard<std::mutex> lock(state_mutex_);

  auto previous_state = fsm_.get_state();
  auto new_state = fsm_.handle_event(event);

  if (previous_state != new_state) {
    rise_motion_messages::msg::StateCurrentMsg msg;

    msg.previous_state = static_cast<uint8_t>(previous_state);
    msg.current_state = static_cast<uint8_t>(new_state);

    state_publisher_->publish(msg);
  }
}

/**
 * @brief ROS subscriber callback for motor commands
 *
 * Communication Thread (ROS side) - SEND PATH: ROS → EtherCAT
 *
 * Uses APSA's comm_write() for lock-free transfer to the 1kHz EtherCAT loop.
 * Never blocks the EtherCAT loop.
 */
void EthercatNode::commandCallback(
    const rise_motion_messages::msg::MotorPositions::SharedPtr msg) {
  std::vector<int32_t> positions(msg->positions.begin(), msg->positions.end());

  if (!ec_manager_.set_motor_values_apsa(positions)) {
    RCLCPP_WARN(get_logger(), "Failed to queue motor commands");
  }
}

/**
 * @brief ROS publisher timer callback for motor feedback
 *
 * Communication Thread (ROS side) - RECEIVE PATH: EtherCAT → ROS
 *
 * Uses APSA's comm_read() for lock-free transfer from the 1kHz EtherCAT loop.
 * Only publishes when NEW feedback is available.
 */
void EthercatNode::publishFeedback() {
  std::vector<int32_t> positions;

  if (ethercat_enabled_ && ec_manager_.get_motor_values_apsa(positions)) {
    auto msg = rise_motion_messages::msg::MotorPositions();
    msg.positions.assign(positions.begin(), positions.end());
    feedback_pub_->publish(msg);
  }
}

void EthercatNode::enableServiceCallback(
    const std::shared_ptr<rise_motion_messages::srv::EnableEthercatSrv::Request>
	request,
    std::shared_ptr<rise_motion_messages::srv::EnableEthercatSrv::Response>
	response) {
  if (request->enable && !ethercat_enabled_) {
    RCLCPP_INFO(get_logger(), "Enabling EtherCAT communication");
    if (ec_manager_.init_ec() == EXIT_FAILURE) {
      RCLCPP_ERROR(get_logger(), "Couldn't init ethercat");
      transition_state(StateMachine::Event::ToError);
    } else {
      ec_thread_ =
	  std::make_unique<std::thread>(&ECManager::cyclic_loop, &ec_manager_);
      ethercat_enabled_ = true;
    }
  } else if (!request->enable && ethercat_enabled_) {
    RCLCPP_INFO(get_logger(), "Disabling EtherCAT communication");
    ec_manager_.stop();
    if (ec_thread_ && ec_thread_->joinable()) {
      ec_thread_->join();
    }
    ethercat_enabled_ = false;
  }

  response->status_enable = ethercat_enabled_ ? 1 : 0;
}

void EthercatNode::switchModeServiceCallback(
  const std::shared_ptr<rise_motion_messages::srv::SwitchModeOfOperationSrv::Request> request,
  std::shared_ptr<rise_motion_messages::srv::SwitchModeOfOperationSrv::Response> response) {

  StateMachine::State current_state;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state = fsm_.get_state();
  }

  if (!ec_manager_.is_running() || current_state != StateMachine::State::Initialized) {
    response->success = false;
    response->message = "rise-motion is not in INITIALIZED";
    return;
  }

  response->success = ec_manager_.request_calibrating_state(request->mode_of_operation);
  response->message = response->success ? "Switching Mode of Operation requested" : "Could not transition to CALIBRATING";
}

void EthercatNode::requestInitializedServiceCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {

  StateMachine::State current_state;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state = fsm_.get_state();
  }

  if (current_state != StateMachine::State::Calibrating && current_state != StateMachine::State::Operational) {
    response->success = false;
    response->message = "rise-motion must be in state CALIBRATING or OPERATIONAL to switch to INITIALIZED";
    return;
  }

  response->success = ec_manager_.request_initialized_state();
  response->message = response->success ? "Transition to INITIALIZED requested" : "Could not transition to INITIALIZED";
}

void EthercatNode::enableMotionServiceCallback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response) {

  StateMachine::State current_state;
  
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state = fsm_.get_state();
  }

  if (request->data) {
    if (current_state != StateMachine::State::Initialized) {
      response->success = false;
      response->message = "EtherCAT is not initialized";
      return;
    }

    response->success = ec_manager_.request_motion_enable(true);
    response->message = "Activation of motor motion requested";

  } else {
    response->success = ec_manager_.request_motion_enable(false);
    response->message = "Deactivation of motor motion requested";
  }
}

void EthercatNode::sdoReadServiceCallback(
    const std::shared_ptr<rise_motion_messages::srv::SDOReadSrv::Request>
	request,
    std::shared_ptr<rise_motion_messages::srv::SDOReadSrv::Response> response) {

  if (!ethercat_enabled_ || !ec_manager_.is_running()) {
    response->status_code = 0;
    return;
  }

  std::vector<uint8> value;
  bool success = ec_manager_.sdo_read(request->device_id, request->index,
				      request->subindex, value, request->value_size);

    if (!success) {
    RCLCPP_WARN(get_logger(), "Read failed");
    response->status_code = 0;
    return;
  }

  response->status_code = 1;
  response->device_id	= request->device_id;
  response->index	= request->index;
  response->subindex	= request->subindex;
  response->value	= value;
  response->value_type = request->value_type;
}

void EthercatNode::sdoWriteServiceCallback(
    const std::shared_ptr<rise_motion_messages::srv::SDOWriteSrv::Request>
	request,
    std::shared_ptr<rise_motion_messages::srv::SDOWriteSrv::Response>
	response) {
  if (!ethercat_enabled_ || !ec_manager_.is_running()) {
    response->status_code = 0;
    return;
  }
  RCLCPP_INFO(get_logger(), "Got sdo_write request");
  bool success = ec_manager_.sdo_write(request->device_id, request->index,
				       request->subindex, request->value);
  RCLCPP_INFO(get_logger(), "%d", success);
  if (!success) {
    RCLCPP_INFO(get_logger(), "Write failed");
    response->status_code = 0;
    return;
  }

  response->status_code = 1;
  response->device_id	= request->device_id;
  response->index	= request->index;
  response->subindex	= request->subindex;
  response->value_type = request->value_type;
}
