#pragma once
#include <atomic>
#include <cstdint>
#include <rclcpp/logger.hpp>
#include <soem/soem.h>
#include <vector>
#include <chrono>

#include <rise_motion/cia402.hpp>
#include <rise_motion/apsa.hpp>

#define IOMAP_SIZE 4096

class ECManager {
public:
  ECManager();
  ECManager(const std::string interface, int cycle_period_ms);

  enum class StateEvent {
    Initialized,
    Calibrating,
    MotionEnabled,
    MotionDisabled,
    Error
  };

  void set_state_callback(std::function<void(StateEvent)> callback);

  int init_ec();
  void cyclic_loop();
  bool is_running();
  void stop();

  bool request_motion_enable(bool enable);
  bool request_calibrating_state(int8 mode_of_operation);
  bool request_initialized_state(void);

  // APSA-based motor value transfer (lock-free)
  bool get_motor_values_apsa(std::vector<int32_t>& motor_values);
  bool set_motor_values_apsa(const std::vector<int32_t>& motor_values);

  // Wrappers for SOEM ecx_SDOwrite, ecx_SDOread
  bool sdo_read(uint16 device_id, uint16 index, uint8 subindex, std::vector<uint8>& value, uint8 value_size);
  bool sdo_write(uint16 device_id, uint16 index, uint8 subindex, std::vector<uint8>& value);
  bool check_sdo_value(uint16 device_id, uint16 index, uint8 subindex, const std::vector<uint8> &expected);

private:
  std::function<void(StateEvent)> state_callback_;
  std::atomic<bool> motion_enable_requested_{false};
  std::atomic<bool> calibrating_requested_{false};
  std::atomic<int8> requested_mode_of_operation_{0};

  void notify_state_event(StateEvent event);

  uint16 transition_ec(uint16 state);
  static ECManager *callback_instance_;
  bool transition_motors_to(CiA402Motor::State state);
  bool set_pdo_map(uint16 device_id, uint16 map_index, const std::vector<pdoMap::PDOMappingEntry> &entries);
  bool config_pdo_mapping(uint16 device_id);
  static int config_pdo_mapping_callback(ecx_contextt *ctx, uint16 device_id);
  void shutdown();

  // EtherCAT context and configuration
  int expectedWKC;
  ecx_contextt ctx;
  uint8_t IOMap[IOMAP_SIZE];
  std::vector<CiA402Motor> motors;

  std::atomic<bool> running_{false};
  const std::string interface;
  const rclcpp::Logger logger;

  std::chrono::time_point<std::chrono::steady_clock> next;
  const std::chrono::duration<long, std::ratio<1,1000>> period; // period in ms

  // APSA instances for lock-free communication
  // cmd_apsa: ROS → EtherCAT (motor commands)
  APSA<std::vector<int32_t>> cmd_apsa;

  // feedback_apsa: EtherCAT → ROS (motor feedback)
  APSA<std::vector<int32_t>> feedback_apsa;
};
