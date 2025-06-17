#include <yaml-cpp/yaml.h>

#include <cmath>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <fstream>
#include <iostream>
#include <filesystem>

// DDS
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

// IDL
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
using namespace unitree::robot::b2;

static const std::string HG_CMD_TOPIC = "rt/lowcmd";
static const std::string HG_STATE_TOPIC = "rt/lowstate";

using namespace unitree::common;
using namespace unitree::robot;

const int G1_NUM_MOTOR = 29;

template <typename T>
class DataBuffer {
 public:
  void SetData(const T &newData) {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = std::make_shared<T>(newData);
  }

  std::shared_ptr<const T> GetData() {
    std::shared_lock<std::shared_mutex> lock(mutex);
    return data ? data : nullptr;
  }

  void Clear() {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = nullptr;
  }

 private:
  std::shared_ptr<T> data;
  std::shared_mutex mutex;
};

struct ImuState {
  std::array<float, 3> rpy = {};
  std::array<float, 3> omega = {};
};

struct MotorCommand {
  std::array<float, G1_NUM_MOTOR> q_target = {};
  std::array<float, G1_NUM_MOTOR> dq_target = {};
  std::array<float, G1_NUM_MOTOR> kp = {};
  std::array<float, G1_NUM_MOTOR> kd = {};
  std::array<float, G1_NUM_MOTOR> tau_ff = {};
};

struct MotorState {
  std::array<float, G1_NUM_MOTOR> q = {};
  std::array<float, G1_NUM_MOTOR> dq = {};
};

enum MotorType { GearboxS = 0, GearboxM = 1, GearboxL = 2 };

std::array<MotorType, G1_NUM_MOTOR> G1MotorType{
    // clang-format off
    // legs
    GearboxM, GearboxM, GearboxM, GearboxL, GearboxS, GearboxS,
    GearboxM, GearboxM, GearboxM, GearboxL, GearboxS, GearboxS,
    // waist
    GearboxM, GearboxS, GearboxS,
    // arms
    GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS,
    GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS
    // clang-format on
};

enum PRorAB { PR = 0, AB = 1 };

enum G1JointValidIndex {
  LeftShoulderPitch = 15,
  LeftShoulderRoll = 16,
  LeftShoulderYaw = 17,
  LeftElbow = 18,
  LeftWristRoll = 19,
  LeftWristPitch = 20,
  LeftWristYaw = 21,
  RightShoulderPitch = 22,
  RightShoulderRoll = 23,
  RightShoulderYaw = 24,
  RightElbow = 25,
  RightWristRoll = 26,
  RightWristPitch = 27,
  RightWristYaw = 28
};

// Runtime-configurable pose structure
struct PoseConfig {
  // Fight pose
  double fight_left_shoulder_pitch = -0.8;
  double fight_left_shoulder_roll = 0.3;
  double fight_left_shoulder_yaw = 0.0;
  double fight_left_elbow = 1.5;
  double fight_left_wrist_roll = 0.0;
  double fight_left_wrist_pitch = 0.0;
  double fight_left_wrist_yaw = 0.0;
  
  double fight_right_shoulder_pitch = -0.5;
  double fight_right_shoulder_roll = -0.2;
  double fight_right_shoulder_yaw = 0.0;
  double fight_right_elbow = 1.2;
  double fight_right_wrist_roll = 0.0;
  double fight_right_wrist_pitch = 0.0;
  double fight_right_wrist_yaw = 0.0;
  
  // Punch pose
  double punch_left_shoulder_pitch = -0.8;  // Same as fight pose
  double punch_left_shoulder_roll = 0.3;
  double punch_left_shoulder_yaw = 0.0;
  double punch_left_elbow = 1.5;
  double punch_left_wrist_roll = 0.0;
  double punch_left_wrist_pitch = 0.0;
  double punch_left_wrist_yaw = 0.0;
  
  double punch_right_shoulder_pitch = -0.3;
  double punch_right_shoulder_roll = -0.1;
  double punch_right_shoulder_yaw = 0.2;
  double punch_right_elbow = 0.3;
  double punch_right_wrist_roll = 0.0;
  double punch_right_wrist_pitch = 0.0;
  double punch_right_wrist_yaw = 0.0;
  
  // Timing
  double stage1_duration = 3.0;
  double stage2_duration = 4.0;
  double stage3_duration = 2.0;
  double stage4_duration = 2.0;
  double pause_duration = 1.0;
};

inline uint32_t Crc32Core(uint32_t *ptr, uint32_t len) {
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t CRC32 = 0xFFFFFFFF;
  const uint32_t dwPolynomial = 0x04c11db7;
  for (uint32_t i = 0; i < len; i++) {
    xbit = 1 << 31;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32; bits++) {
      if (CRC32 & 0x80000000) {
        CRC32 <<= 1;
        CRC32 ^= dwPolynomial;
      } else
        CRC32 <<= 1;
      if (data & xbit) CRC32 ^= dwPolynomial;

      xbit >>= 1;
    }
  }
  return CRC32;
};

float GetMotorKp(MotorType type) {
  switch (type) {
    case GearboxS:
      return 40;
    case GearboxM:
      return 40;
    case GearboxL:
      return 100;
    default:
      return 0;
  }
}

float GetMotorKd(MotorType type) {
  switch (type) {
    case GearboxS:
      return 1;
    case GearboxM:
      return 1;
    case GearboxL:
      return 1;
    default:
      return 0;
  }
}

class G1InteractiveFightExample {
 private:
  double time_;
  double control_dt_;           // [2ms]
  PRorAB mode_;
  uint8_t mode_machine_;
  std::string config_file_path_;
  
  PoseConfig current_config_;
  std::filesystem::file_time_type last_config_write_time_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_;

  std::shared_ptr<MotionSwitcherClient> msc;

 public:
  G1InteractiveFightExample(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        mode_(PR),
        mode_machine_(0),
        config_file_path_("fight_pose_config.yaml") {
    ChannelFactory::Instance()->Init(0, networkInterface);

    msc.reset(new MotionSwitcherClient());
    msc->SetTimeout(5.0F);
    msc->Init();

    /*Shut down motion control-related service*/
    while(queryMotionStatus())
    {
        std::cout << "Try to deactivate the motion control-related service." << std::endl;
        int32_t ret = msc->ReleaseMode(); 
        if (ret == 0) {
            std::cout << "ReleaseMode succeeded." << std::endl;
        } else {
            std::cout << "ReleaseMode failed. Error code: " << ret << std::endl;
        }
        sleep(5);
    }

    // Create initial config file
    createInitialConfigFile();
    
    // Load initial configuration
    loadConfiguration();

    // create publisher
    lowcmd_publisher_.reset(
        new ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(HG_CMD_TOPIC));
    lowcmd_publisher_->InitChannel();

    // create subscriber
    lowstate_subscriber_.reset(
        new ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(
            HG_STATE_TOPIC));
    lowstate_subscriber_->InitChannel(
        std::bind(&G1InteractiveFightExample::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1InteractiveFightExample::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1InteractiveFightExample::Control, this);
        
    std::cout << "=== G1 Interactive Fight Pose Example ===" << std::endl;
    std::cout << "Configuration file: " << config_file_path_ << std::endl;
    std::cout << "Edit the config file while running to see changes in real-time!" << std::endl;
    std::cout << "Sequence: Zero Pose -> Fight Pose -> Punch -> Fight Pose (repeats)" << std::endl;
    std::cout << "=========================================" << std::endl;
  }
  
  void createInitialConfigFile() {
    if (std::filesystem::exists(config_file_path_)) {
      std::cout << "Config file already exists: " << config_file_path_ << std::endl;
      return;
    }
    
    std::ofstream config_file(config_file_path_);
    config_file << "# G1 Fight Pose Configuration\n";
    config_file << "# Edit these values while the program is running to see changes!\n";
    config_file << "# All angles are in radians\n\n";
    
    config_file << "# Fight Pose Configuration\n";
    config_file << "fight_pose:\n";
    config_file << "  left_arm:\n";
    config_file << "    shoulder_pitch: -0.8   # Negative = raise arm up\n";
    config_file << "    shoulder_roll: 0.3     # Positive = move arm outward\n";
    config_file << "    shoulder_yaw: 0.0      # Rotation\n";
    config_file << "    elbow: 1.5             # Positive = bend elbow\n";
    config_file << "    wrist_roll: 0.0        # Wrist rotation\n";
    config_file << "    wrist_pitch: 0.0       # Wrist pitch\n";
    config_file << "    wrist_yaw: 0.0         # Wrist yaw\n";
    config_file << "  right_arm:\n";
    config_file << "    shoulder_pitch: -0.5\n";
    config_file << "    shoulder_roll: -0.2    # Negative = move arm inward\n";
    config_file << "    shoulder_yaw: 0.0\n";
    config_file << "    elbow: 1.2\n";
    config_file << "    wrist_roll: 0.0\n";
    config_file << "    wrist_pitch: 0.0\n";
    config_file << "    wrist_yaw: 0.0\n\n";
    
    config_file << "# Punch Pose Configuration\n";
    config_file << "punch_pose:\n";
    config_file << "  left_arm:\n";
    config_file << "    shoulder_pitch: -0.8   # Left arm stays in guard\n";
    config_file << "    shoulder_roll: 0.3\n";
    config_file << "    shoulder_yaw: 0.0\n";
    config_file << "    elbow: 1.5\n";
    config_file << "    wrist_roll: 0.0\n";
    config_file << "    wrist_pitch: 0.0\n";
    config_file << "    wrist_yaw: 0.0\n";
    config_file << "  right_arm:\n";
    config_file << "    shoulder_pitch: -0.3   # Extended punch\n";
    config_file << "    shoulder_roll: -0.1\n";
    config_file << "    shoulder_yaw: 0.2      # Slight rotation for punch\n";
    config_file << "    elbow: 0.3             # Mostly extended\n";
    config_file << "    wrist_roll: 0.0\n";
    config_file << "    wrist_pitch: 0.0\n";
    config_file << "    wrist_yaw: 0.0\n\n";
    
    config_file << "# Timing Configuration (seconds)\n";
    config_file << "timing:\n";
    config_file << "  stage1_duration: 3.0   # Time to move to zero pose\n";
    config_file << "  stage2_duration: 4.0   # Time to move to fight pose\n";
    config_file << "  stage3_duration: 2.0   # Time to throw punch\n";
    config_file << "  stage4_duration: 2.0   # Time to return to fight pose\n";
    config_file << "  pause_duration: 1.0    # Pause between cycles\n";
    
    config_file.close();
    std::cout << "Created initial config file: " << config_file_path_ << std::endl;
  }
  
  void loadConfiguration() {
    try {
      if (!std::filesystem::exists(config_file_path_)) {
        std::cout << "Config file not found, using defaults" << std::endl;
        return;
      }
      
      // Check if file has been modified
      auto write_time = std::filesystem::last_write_time(config_file_path_);
      if (write_time == last_config_write_time_) {
        return; // No changes
      }
      last_config_write_time_ = write_time;
      
      YAML::Node config = YAML::LoadFile(config_file_path_);
      
      // Load fight pose
      if (config["fight_pose"]) {
        auto fight = config["fight_pose"];
        if (fight["left_arm"]) {
          auto left = fight["left_arm"];
          current_config_.fight_left_shoulder_pitch = left["shoulder_pitch"].as<double>(current_config_.fight_left_shoulder_pitch);
          current_config_.fight_left_shoulder_roll = left["shoulder_roll"].as<double>(current_config_.fight_left_shoulder_roll);
          current_config_.fight_left_shoulder_yaw = left["shoulder_yaw"].as<double>(current_config_.fight_left_shoulder_yaw);
          current_config_.fight_left_elbow = left["elbow"].as<double>(current_config_.fight_left_elbow);
          current_config_.fight_left_wrist_roll = left["wrist_roll"].as<double>(current_config_.fight_left_wrist_roll);
          current_config_.fight_left_wrist_pitch = left["wrist_pitch"].as<double>(current_config_.fight_left_wrist_pitch);
          current_config_.fight_left_wrist_yaw = left["wrist_yaw"].as<double>(current_config_.fight_left_wrist_yaw);
        }
        if (fight["right_arm"]) {
          auto right = fight["right_arm"];
          current_config_.fight_right_shoulder_pitch = right["shoulder_pitch"].as<double>(current_config_.fight_right_shoulder_pitch);
          current_config_.fight_right_shoulder_roll = right["shoulder_roll"].as<double>(current_config_.fight_right_shoulder_roll);
          current_config_.fight_right_shoulder_yaw = right["shoulder_yaw"].as<double>(current_config_.fight_right_shoulder_yaw);
          current_config_.fight_right_elbow = right["elbow"].as<double>(current_config_.fight_right_elbow);
          current_config_.fight_right_wrist_roll = right["wrist_roll"].as<double>(current_config_.fight_right_wrist_roll);
          current_config_.fight_right_wrist_pitch = right["wrist_pitch"].as<double>(current_config_.fight_right_wrist_pitch);
          current_config_.fight_right_wrist_yaw = right["wrist_yaw"].as<double>(current_config_.fight_right_wrist_yaw);
        }
      }
      
      // Load punch pose
      if (config["punch_pose"]) {
        auto punch = config["punch_pose"];
        if (punch["left_arm"]) {
          auto left = punch["left_arm"];
          current_config_.punch_left_shoulder_pitch = left["shoulder_pitch"].as<double>(current_config_.punch_left_shoulder_pitch);
          current_config_.punch_left_shoulder_roll = left["shoulder_roll"].as<double>(current_config_.punch_left_shoulder_roll);
          current_config_.punch_left_shoulder_yaw = left["shoulder_yaw"].as<double>(current_config_.punch_left_shoulder_yaw);
          current_config_.punch_left_elbow = left["elbow"].as<double>(current_config_.punch_left_elbow);
          current_config_.punch_left_wrist_roll = left["wrist_roll"].as<double>(current_config_.punch_left_wrist_roll);
          current_config_.punch_left_wrist_pitch = left["wrist_pitch"].as<double>(current_config_.punch_left_wrist_pitch);
          current_config_.punch_left_wrist_yaw = left["wrist_yaw"].as<double>(current_config_.punch_left_wrist_yaw);
        }
        if (punch["right_arm"]) {
          auto right = punch["right_arm"];
          current_config_.punch_right_shoulder_pitch = right["shoulder_pitch"].as<double>(current_config_.punch_right_shoulder_pitch);
          current_config_.punch_right_shoulder_roll = right["shoulder_roll"].as<double>(current_config_.punch_right_shoulder_roll);
          current_config_.punch_right_shoulder_yaw = right["shoulder_yaw"].as<double>(current_config_.punch_right_shoulder_yaw);
          current_config_.punch_right_elbow = right["elbow"].as<double>(current_config_.punch_right_elbow);
          current_config_.punch_right_wrist_roll = right["wrist_roll"].as<double>(current_config_.punch_right_wrist_roll);
          current_config_.punch_right_wrist_pitch = right["wrist_pitch"].as<double>(current_config_.punch_right_wrist_pitch);
          current_config_.punch_right_wrist_yaw = right["wrist_yaw"].as<double>(current_config_.punch_right_wrist_yaw);
        }
      }
      
      // Load timing
      if (config["timing"]) {
        auto timing = config["timing"];
        current_config_.stage1_duration = timing["stage1_duration"].as<double>(current_config_.stage1_duration);
        current_config_.stage2_duration = timing["stage2_duration"].as<double>(current_config_.stage2_duration);
        current_config_.stage3_duration = timing["stage3_duration"].as<double>(current_config_.stage3_duration);
        current_config_.stage4_duration = timing["stage4_duration"].as<double>(current_config_.stage4_duration);
        current_config_.pause_duration = timing["pause_duration"].as<double>(current_config_.pause_duration);
      }
      
      std::cout << "✓ Configuration reloaded from " << config_file_path_ << std::endl;
      
    } catch (const std::exception& e) {
      std::cout << "Error loading config: " << e.what() << std::endl;
    }
  }

  void ReportRPY() {
    const std::shared_ptr<const ImuState> imu_tmp_ptr =
        imu_state_buffer_.GetData();
    if (imu_tmp_ptr) {
      std::cout << "rpy: [" << imu_tmp_ptr->rpy.at(0) << ", "
                << imu_tmp_ptr->rpy.at(1) << ", " << imu_tmp_ptr->rpy.at(2)
                << "]" << std::endl;
    }
  }

  void LowStateHandler(const void *message) {
    unitree_hg::msg::dds_::LowState_ low_state =
        *(const unitree_hg::msg::dds_::LowState_ *)message;

    if (low_state.crc() !=
        Crc32Core((uint32_t *)&low_state,
                  (sizeof(unitree_hg::msg::dds_::LowState_) >> 2) - 1)) {
      std::cout << "low_state CRC Error" << std::endl;
      return;
    }

    // get motor state
    MotorState ms_tmp;
    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
      ms_tmp.q.at(i) = low_state.motor_state()[i].q();
      ms_tmp.dq.at(i) = low_state.motor_state()[i].dq();
    }
    motor_state_buffer_.SetData(ms_tmp);

    // get imu state
    ImuState imu_tmp;
    imu_tmp.omega = low_state.imu_state().gyroscope();
    imu_tmp.rpy = low_state.imu_state().rpy();
    imu_state_buffer_.SetData(imu_tmp);

    // update mode machine
    if (mode_machine_ != low_state.mode_machine()) {
      if (mode_machine_ == 0)
        std::cout << "G1 type: " << unsigned(low_state.mode_machine())
                  << std::endl;
      mode_machine_ = low_state.mode_machine();
    }
  }

  void LowCommandWriter() {
    unitree_hg::msg::dds_::LowCmd_ dds_low_command;
    dds_low_command.mode_pr() = mode_;
    dds_low_command.mode_machine() = mode_machine_;

    const std::shared_ptr<const MotorCommand> mc =
        motor_command_buffer_.GetData();
    if (mc) {
      for (size_t i = 0; i < G1_NUM_MOTOR; i++) {
        dds_low_command.motor_cmd().at(i).mode() = 1;  // 1:Enable, 0:Disable
        dds_low_command.motor_cmd().at(i).tau() = mc->tau_ff.at(i);
        dds_low_command.motor_cmd().at(i).q() = mc->q_target.at(i);
        dds_low_command.motor_cmd().at(i).dq() = mc->dq_target.at(i);
        dds_low_command.motor_cmd().at(i).kp() = mc->kp.at(i);
        dds_low_command.motor_cmd().at(i).kd() = mc->kd.at(i);
      }

      dds_low_command.crc() = Crc32Core((uint32_t *)&dds_low_command,
                                        (sizeof(dds_low_command) >> 2) - 1);
      lowcmd_publisher_->Write(dds_low_command);
    }
  }

  double interpolate(double start, double end, double ratio) {
    return start + (end - start) * ratio;
  }

  void setArmTargets(MotorCommand& cmd, 
                     double left_shoulder_pitch, double left_shoulder_roll, double left_shoulder_yaw,
                     double left_elbow, double left_wrist_roll, double left_wrist_pitch, double left_wrist_yaw,
                     double right_shoulder_pitch, double right_shoulder_roll, double right_shoulder_yaw,
                     double right_elbow, double right_wrist_roll, double right_wrist_pitch, double right_wrist_yaw) {
    
    cmd.q_target.at(LeftShoulderPitch) = left_shoulder_pitch;
    cmd.q_target.at(LeftShoulderRoll) = left_shoulder_roll;
    cmd.q_target.at(LeftShoulderYaw) = left_shoulder_yaw;
    cmd.q_target.at(LeftElbow) = left_elbow;
    cmd.q_target.at(LeftWristRoll) = left_wrist_roll;
    cmd.q_target.at(LeftWristPitch) = left_wrist_pitch;
    cmd.q_target.at(LeftWristYaw) = left_wrist_yaw;
    
    cmd.q_target.at(RightShoulderPitch) = right_shoulder_pitch;
    cmd.q_target.at(RightShoulderRoll) = right_shoulder_roll;
    cmd.q_target.at(RightShoulderYaw) = right_shoulder_yaw;
    cmd.q_target.at(RightElbow) = right_elbow;
    cmd.q_target.at(RightWristRoll) = right_wrist_roll;
    cmd.q_target.at(RightWristPitch) = right_wrist_pitch;
    cmd.q_target.at(RightWristYaw) = right_wrist_yaw;
  }

  void Control() {
    // Check for configuration changes every 100 control cycles (~200ms)
    static int config_check_counter = 0;
    if (++config_check_counter >= 100) {
      loadConfiguration();
      config_check_counter = 0;
    }
    
    MotorCommand motor_command_tmp;
    const std::shared_ptr<const MotorState> ms = motor_state_buffer_.GetData();

    if (ms) {
      time_ += control_dt_;
      
      double total_cycle_time = current_config_.stage1_duration + current_config_.stage2_duration + 
                               current_config_.stage3_duration + current_config_.stage4_duration + 
                               current_config_.pause_duration;
      double cycle_time = fmod(time_, total_cycle_time);
      
      // Initialize all motors with default values
      for (int i = 0; i < G1_NUM_MOTOR; ++i) {
        motor_command_tmp.tau_ff.at(i) = 0.0;
        motor_command_tmp.dq_target.at(i) = 0.0;
        motor_command_tmp.kp.at(i) = GetMotorKp(G1MotorType[i]);
        motor_command_tmp.kd.at(i) = GetMotorKd(G1MotorType[i]);
        
        // Set non-arm joints to zero
        if (i < LeftShoulderPitch) {
          motor_command_tmp.q_target.at(i) = 0.0;
        }
      }
      
      if (cycle_time < current_config_.stage1_duration) {
        // [Stage 1]: Move to zero posture
        double ratio = std::clamp(cycle_time / current_config_.stage1_duration, 0.0, 1.0);
        
        for (int i = LeftShoulderPitch; i <= RightWristYaw; ++i) {
          double q_des = 0.0;
          motor_command_tmp.q_target.at(i) = interpolate(ms->q.at(i), q_des, ratio);
        }
        
        if (cycle_time < 0.1) {
          std::cout << "Stage 1: Moving to zero pose..." << std::endl;
        }
        
      } else if (cycle_time < current_config_.stage1_duration + current_config_.stage2_duration) {
        // [Stage 2]: Move to fight pose
        double stage_time = cycle_time - current_config_.stage1_duration;
        double ratio = std::clamp(stage_time / current_config_.stage2_duration, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(0.0, current_config_.fight_left_shoulder_pitch, ratio),
                     interpolate(0.0, current_config_.fight_left_shoulder_roll, ratio),
                     interpolate(0.0, current_config_.fight_left_shoulder_yaw, ratio),
                     interpolate(0.0, current_config_.fight_left_elbow, ratio),
                     interpolate(0.0, current_config_.fight_left_wrist_roll, ratio),
                     interpolate(0.0, current_config_.fight_left_wrist_pitch, ratio),
                     interpolate(0.0, current_config_.fight_left_wrist_yaw, ratio),
                     interpolate(0.0, current_config_.fight_right_shoulder_pitch, ratio),
                     interpolate(0.0, current_config_.fight_right_shoulder_roll, ratio),
                     interpolate(0.0, current_config_.fight_right_shoulder_yaw, ratio),
                     interpolate(0.0, current_config_.fight_right_elbow, ratio),
                     interpolate(0.0, current_config_.fight_right_wrist_roll, ratio),
                     interpolate(0.0, current_config_.fight_right_wrist_pitch, ratio),
                     interpolate(0.0, current_config_.fight_right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 2: Moving to fight pose..." << std::endl;
        }
        
      } else if (cycle_time < current_config_.stage1_duration + current_config_.stage2_duration + current_config_.stage3_duration) {
        // [Stage 3]: Throw punch
        double stage_time = cycle_time - current_config_.stage1_duration - current_config_.stage2_duration;
        double ratio = std::clamp(stage_time / current_config_.stage3_duration, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(current_config_.fight_left_shoulder_pitch, current_config_.punch_left_shoulder_pitch, ratio),
                     interpolate(current_config_.fight_left_shoulder_roll, current_config_.punch_left_shoulder_roll, ratio),
                     interpolate(current_config_.fight_left_shoulder_yaw, current_config_.punch_left_shoulder_yaw, ratio),
                     interpolate(current_config_.fight_left_elbow, current_config_.punch_left_elbow, ratio),
                     interpolate(current_config_.fight_left_wrist_roll, current_config_.punch_left_wrist_roll, ratio),
                     interpolate(current_config_.fight_left_wrist_pitch, current_config_.punch_left_wrist_pitch, ratio),
                     interpolate(current_config_.fight_left_wrist_yaw, current_config_.punch_left_wrist_yaw, ratio),
                     interpolate(current_config_.fight_right_shoulder_pitch, current_config_.punch_right_shoulder_pitch, ratio),
                     interpolate(current_config_.fight_right_shoulder_roll, current_config_.punch_right_shoulder_roll, ratio),
                     interpolate(current_config_.fight_right_shoulder_yaw, current_config_.punch_right_shoulder_yaw, ratio),
                     interpolate(current_config_.fight_right_elbow, current_config_.punch_right_elbow, ratio),
                     interpolate(current_config_.fight_right_wrist_roll, current_config_.punch_right_wrist_roll, ratio),
                     interpolate(current_config_.fight_right_wrist_pitch, current_config_.punch_right_wrist_pitch, ratio),
                     interpolate(current_config_.fight_right_wrist_yaw, current_config_.punch_right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 3: Throwing punch..." << std::endl;
        }
        
      } else if (cycle_time < current_config_.stage1_duration + current_config_.stage2_duration + current_config_.stage3_duration + current_config_.stage4_duration) {
        // [Stage 4]: Return to fight pose
        double stage_time = cycle_time - current_config_.stage1_duration - current_config_.stage2_duration - current_config_.stage3_duration;
        double ratio = std::clamp(stage_time / current_config_.stage4_duration, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(current_config_.punch_left_shoulder_pitch, current_config_.fight_left_shoulder_pitch, ratio),
                     interpolate(current_config_.punch_left_shoulder_roll, current_config_.fight_left_shoulder_roll, ratio),
                     interpolate(current_config_.punch_left_shoulder_yaw, current_config_.fight_left_shoulder_yaw, ratio),
                     interpolate(current_config_.punch_left_elbow, current_config_.fight_left_elbow, ratio),
                     interpolate(current_config_.punch_left_wrist_roll, current_config_.fight_left_wrist_roll, ratio),
                     interpolate(current_config_.punch_left_wrist_pitch, current_config_.fight_left_wrist_pitch, ratio),
                     interpolate(current_config_.punch_left_wrist_yaw, current_config_.fight_left_wrist_yaw, ratio),
                     interpolate(current_config_.punch_right_shoulder_pitch, current_config_.fight_right_shoulder_pitch, ratio),
                     interpolate(current_config_.punch_right_shoulder_roll, current_config_.fight_right_shoulder_roll, ratio),
                     interpolate(current_config_.punch_right_shoulder_yaw, current_config_.fight_right_shoulder_yaw, ratio),
                     interpolate(current_config_.punch_right_elbow, current_config_.fight_right_elbow, ratio),
                     interpolate(current_config_.punch_right_wrist_roll, current_config_.fight_right_wrist_roll, ratio),
                     interpolate(current_config_.punch_right_wrist_pitch, current_config_.fight_right_wrist_pitch, ratio),
                     interpolate(current_config_.punch_right_wrist_yaw, current_config_.fight_right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 4: Returning to fight pose..." << std::endl;
        }
        
      } else {
        // [Stage 5]: Pause in fight pose
        setArmTargets(motor_command_tmp,
                     current_config_.fight_left_shoulder_pitch, current_config_.fight_left_shoulder_roll, current_config_.fight_left_shoulder_yaw,
                     current_config_.fight_left_elbow, current_config_.fight_left_wrist_roll, current_config_.fight_left_wrist_pitch, current_config_.fight_left_wrist_yaw,
                     current_config_.fight_right_shoulder_pitch, current_config_.fight_right_shoulder_roll, current_config_.fight_right_shoulder_yaw,
                     current_config_.fight_right_elbow, current_config_.fight_right_wrist_roll, current_config_.fight_right_wrist_pitch, current_config_.fight_right_wrist_yaw);
        
        double stage_time = cycle_time - current_config_.stage1_duration - current_config_.stage2_duration - current_config_.stage3_duration - current_config_.stage4_duration;
        if (stage_time < 0.1) {
          std::cout << "Stage 5: Pause in fight pose... (cycle will restart)" << std::endl;
        }
      }

      motor_command_buffer_.SetData(motor_command_tmp);
    }
  }

  std::string queryServiceName(std::string form,std::string name)
  {
      if(form == "0")
      {
          if(name == "normal" ) return "sport_mode"; 
          if(name == "ai" ) return "ai_sport"; 
          if(name == "advanced" ) return "advanced_sport"; 
      }
      else
      {
          if(name == "ai-w" ) return "wheeled_sport(go2W)"; 
          if(name == "normal-w" ) return "wheeled_sport(b2W)";
      }
      return "";
  }

  int queryMotionStatus()
  {
      std::string robotForm,motionName;
      int motionStatus;
      int32_t ret = msc->CheckMode(robotForm,motionName);
      if (ret == 0) {
          std::cout << "CheckMode succeeded." << std::endl;
      } else {
          std::cout << "CheckMode failed. Error code: " << ret << std::endl;
      }
      if(motionName.empty())
      {
          std::cout << "The motion control-related service is deactivated." << std::endl;
          motionStatus = 0;
      }
      else
      {
          std::string serviceName = queryServiceName(robotForm,motionName);
          std::cout << "Service: "<< serviceName<< " is activate" << std::endl;
          motionStatus = 1;
      }
      return motionStatus;
  }
};

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: g1_fight_pose_interactive network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1InteractiveFightExample custom(networkInterface);

  while (true) sleep(10);

  return 0;
}

