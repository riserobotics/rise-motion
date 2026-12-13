#pragma once
#include <map>
#include <rclcpp/logger.hpp>
#include <string>
#include <utility>
#include "rise_motion_messages/msg/state_current_msg.hpp"

class StateMachine {
public:
  enum class State {
      Idle = rise_motion_messages::msg::StateCurrentMsg::IDLE,
      Initialized = rise_motion_messages::msg::StateCurrentMsg::INITIALIZED,
      Operational = rise_motion_messages::msg::StateCurrentMsg::OPERATIONAL,
      Error = rise_motion_messages::msg::StateCurrentMsg::ERROR,
      Calibrating = rise_motion_messages::msg::StateCurrentMsg::CALIBRATING
  };
  enum class Event { ToIdle, ToInitialized, ToOperational, ToError, ToCalibrating };

  StateMachine();

  State handle_event(Event e);
  void set_state(State s);
  State get_state();
  static std::string state_to_string(State s);
  static std::string event_to_string(Event e);

private:
  State state;
  static std::map<std::pair<State, Event>, State> transition_table;
  static rclcpp::Logger logger;
};
