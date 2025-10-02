/**
 * @file g1_pose_editor.cpp
 * @brief Real-time pose editor for Unitree G1 humanoid robot arm control
 * 
 * This program provides an interactive pose editing system that:
 * 1. Creates and monitors a YAML configuration file (current_pose.yaml)
 * 2. Reloads configuration automatically when the file changes
 * 3. Smoothly transitions to new poses or joint angle adjustments
 * 4. Supports predefined poses (zero, fight_guard, punch_ready, punch_extended)
 * 5. Allows custom pose creation and real-time tweaking
 * 
 * The robot continuously monitors the config file and smoothly animates
 * to any changes, making it easy to create and fine-tune arm poses.
 * 
 * USAGE:
 * 1. Run the program (it creates current_pose.yaml if not present)
 * 2. Edit current_pose.yaml in a text editor
 * 3. Save the file - robot immediately transitions to the new pose
 * 4. Iterate on joint angles until you achieve desired pose
 */

#include <yaml-cpp/yaml.h>       // For YAML configuration file parsing

#include <cmath>                  // For mathematical functions
#include <memory>                 // For smart pointers (shared_ptr)
#include <mutex>                  // For thread synchronization
#include <shared_mutex>           // For read-write locks on shared data
#include <fstream>                // For file I/O operations
#include <iostream>               // For console I/O
#include <filesystem>             // For file timestamp monitoring
#include <thread>                 // For sleep operations
#include <chrono>                 // For time-based operations

// DDS (Data Distribution Service) - middleware for real-time communication
#include <unitree/robot/channel/channel_publisher.hpp>   // DDS publisher interface
#include <unitree/robot/channel/channel_subscriber.hpp>  // DDS subscriber interface

// IDL (Interface Definition Language) - message type definitions
#include <unitree/idl/hg/LowCmd_.hpp>    // Low-level command messages
#include <unitree/idl/hg/LowState_.hpp>  // Low-level state messages

// Motion switcher client for deactivating built-in motion services
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
using namespace unitree::robot::b2;

// DDS topic names for low-level robot communication
static const std::string HG_CMD_TOPIC = "rt/lowcmd";      ///< Topic for sending low-level motor commands
static const std::string HG_STATE_TOPIC = "rt/lowstate";  ///< Topic for receiving robot state feedback

using namespace unitree::common;
using namespace unitree::robot;

/// Total number of controllable motors on the G1 humanoid robot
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

/**
 * @struct ArmPose
 * @brief Complete arm pose configuration for both arms (14 joints total)
 * 
 * Contains target joint angles for all 14 arm joints:
 * - Left arm: 7 DOF (shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw)
 * - Right arm: 7 DOF (shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw)
 * 
 * All angles are in radians. Default initialization is zero pose (arms at sides).
 */
struct ArmPose {
  double left_shoulder_pitch = 0.0;   ///< Left shoulder pitch - arm up(negative)/down(positive)
  double left_shoulder_roll = 0.0;    ///< Left shoulder roll - arm out(positive)/in(negative)
  double left_shoulder_yaw = 0.0;     ///< Left shoulder yaw - internal rotation
  double left_elbow = 0.0;            ///< Left elbow pitch - bend(negative)
  double left_wrist_roll = 0.0;       ///< Left wrist roll - twist
  double left_wrist_pitch = 0.0;      ///< Left wrist pitch - up/down
  double left_wrist_yaw = 0.0;        ///< Left wrist yaw - side rotation
  
  double right_shoulder_pitch = 0.0;  ///< Right shoulder pitch - arm up(negative)/down(positive)
  double right_shoulder_roll = 0.0;   ///< Right shoulder roll - arm out(negative)/in(positive)
  double right_shoulder_yaw = 0.0;    ///< Right shoulder yaw - internal rotation
  double right_elbow = 0.0;           ///< Right elbow pitch - bend(negative)
  double right_wrist_roll = 0.0;      ///< Right wrist roll - twist
  double right_wrist_pitch = 0.0;     ///< Right wrist pitch - up/down
  double right_wrist_yaw = 0.0;       ///< Right wrist yaw - side rotation
};

/**
 * @struct EditorConfig
 * @brief Configuration loaded from YAML file
 * 
 * Stores the current state of the pose editor including:
 * - Pose name identifier for switching between predefined poses
 * - Current joint angle values for both arms
 * - Transition timing for smooth motion
 */
struct EditorConfig {
  std::string current_pose_name = "zero";  ///< Name of active pose ("zero", "fight_guard", "punch_ready", "punch_extended", "custom")
  ArmPose current_pose;                    ///< Current target arm pose (14 joint angles)
  double transition_time = 1.0;            ///< Duration for transitioning to new pose (seconds)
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

/**
 * @class G1PoseEditor
 * @brief Real-time pose editor with YAML configuration file monitoring
 * 
 * This class manages:
 * - YAML configuration file creation and monitoring
 * - Automatic reload when config file is modified
 * - Smooth transitions between poses using interpolation
 * - Predefined pose library (zero, fight_guard, punch_ready, punch_extended)
 * - DDS communication (publishing commands, subscribing to state)
 * - Thread-safe data buffers for motor and IMU state
 * - Control loop running at 500Hz (2ms period)
 * 
 * The editor checks for config file changes every ~100ms and initiates
 * smooth transitions when changes are detected.
 */
class G1PoseEditor {
 private:
  double time_;
  double control_dt_;           // [2ms]
  PRorAB mode_;
  uint8_t mode_machine_;
  std::string config_file_path_;
  
  EditorConfig current_config_;
  ArmPose start_pose_;  // Starting pose for transition
  std::filesystem::file_time_type last_config_write_time_;
  bool transitioning_;
  double transition_start_time_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_;

  std::shared_ptr<MotionSwitcherClient> msc;

 public:
  G1PoseEditor(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        mode_(PR),
        mode_machine_(0),
        config_file_path_("current_pose.yaml"),
        transitioning_(false),
        transition_start_time_(0.0) {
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
        std::bind(&G1PoseEditor::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1PoseEditor::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1PoseEditor::Control, this);
        
    std::cout << "=== G1 Pose Editor ===" << std::endl;
    std::cout << "Configuration file: " << config_file_path_ << std::endl;
    std::cout << "Edit poses one at a time in real-time!" << std::endl;
    std::cout << "Current pose: " << current_config_.current_pose_name << std::endl;
    std::cout << "Change pose_name in config to switch poses" << std::endl;
    std::cout << "========================" << std::endl;
    
    printInstructions();
  }
  
  /**
   * @brief Print usage instructions to console
   * 
   * Displays:
   * - How to edit the configuration file
   * - Available predefined poses
   * - How to create custom poses
   * - Real-time adjustment workflow
   */
  void printInstructions() {
    std::cout << "\n=== INSTRUCTIONS ===" << std::endl;
    std::cout << "1. Edit " << config_file_path_ << " to adjust current pose" << std::endl;
    std::cout << "2. Change 'pose_name' to switch between poses:" << std::endl;
    std::cout << "   - zero: All joints at 0" << std::endl;
    std::cout << "   - fight_guard: Defensive fighting stance" << std::endl;
    std::cout << "   - punch_ready: Ready to punch position" << std::endl;
    std::cout << "   - punch_extended: Full punch extension" << std::endl;
    std::cout << "   - custom: Your custom pose" << std::endl;
    std::cout << "3. Adjust joint angles in real-time" << std::endl;
    std::cout << "4. Robot smoothly transitions to new poses/adjustments" << std::endl;
    std::cout << "===================\n" << std::endl;
  }
  
  /**
   * @brief Create initial YAML configuration file if it doesn't exist
   * 
   * Creates a well-documented YAML file with:
   * - Available pose names
   * - Transition time parameter
   * - All 14 arm joint angles initialized to zero
   * - Inline comments explaining each parameter
   * 
   * If file already exists, does nothing.
   */
  void createInitialConfigFile() {
    if (std::filesystem::exists(config_file_path_)) {
      std::cout << "Config file already exists: " << config_file_path_ << std::endl;
      return;
    }
    
    std::ofstream config_file(config_file_path_);
    config_file << "# G1 Pose Editor Configuration\n";
    config_file << "# Edit this file to adjust the current pose in real-time!\n";
    config_file << "# All angles are in radians\n\n";
    
    config_file << "# Available poses: zero, fight_guard, punch_ready, punch_extended, custom\n";
    config_file << "pose_name: \"zero\"\n\n";
    
    config_file << "# Transition time when switching poses (seconds)\n";
    config_file << "transition_time: 1.0\n\n";
    
    config_file << "# Current pose joint angles (radians)\n";
    config_file << "current_pose:\n";
    config_file << "  left_arm:\n";
    config_file << "    shoulder_pitch: 0.0   # Negative = raise arm up\n";
    config_file << "    shoulder_roll: 0.0    # Positive = move arm outward\n";
    config_file << "    shoulder_yaw: 0.0     # Rotation\n";
    config_file << "    elbow: 0.0            # Positive = bend elbow\n";
    config_file << "    wrist_roll: 0.0       # Wrist rotation\n";
    config_file << "    wrist_pitch: 0.0      # Wrist pitch\n";
    config_file << "    wrist_yaw: 0.0        # Wrist yaw\n";
    config_file << "  right_arm:\n";
    config_file << "    shoulder_pitch: 0.0\n";
    config_file << "    shoulder_roll: 0.0    # Negative = move arm inward\n";
    config_file << "    shoulder_yaw: 0.0\n";
    config_file << "    elbow: 0.0\n";
    config_file << "    wrist_roll: 0.0\n";
    config_file << "    wrist_pitch: 0.0\n";
    config_file << "    wrist_yaw: 0.0\n";
    
    config_file.close();
    std::cout << "Created initial config file: " << config_file_path_ << std::endl;
  }
  
  /**
   * @brief Retrieve predefined pose by name
   * 
   * Returns joint angles for built-in poses:
   * - "zero": All joints at 0 (arms at sides)
   * - "fight_guard": Defensive fighting stance
   * - "punch_ready": Chambered punch position
   * - "punch_extended": Full punch extension
   * - "custom" or unknown: Returns zero pose
   * 
   * @param pose_name Name of predefined pose
   * @return ArmPose structure with joint angles (radians)
   */
  ArmPose getPredefinedPose(const std::string& pose_name) {
    ArmPose pose;
    
    if (pose_name == "zero") {
      // All joints at 0 - already initialized
    } else if (pose_name == "fight_guard") {
      // Defensive fighting stance (fine-tuned)
      pose.left_shoulder_pitch = -0.9;
      pose.left_shoulder_roll = 0.2;
      pose.left_shoulder_yaw = -0.1;
      pose.left_elbow = -0.4;
      pose.left_wrist_roll = -0.5;
      pose.right_shoulder_pitch = -0.7;
      pose.right_shoulder_roll = -0.2;
      pose.right_elbow = -0.2;
      pose.right_wrist_roll = 0.5;
    } else if (pose_name == "punch_ready") {
      // Ready to punch position (fine-tuned)
      pose.left_shoulder_pitch = -0.9;
      pose.left_shoulder_roll = 0.2;
      pose.left_shoulder_yaw = -0.1;
      pose.left_elbow = -0.4;
      pose.left_wrist_roll = -0.5;
      pose.right_shoulder_pitch = 0.3;
      pose.right_shoulder_roll = -0.7;
      pose.right_elbow = -0.2;
      pose.right_wrist_roll = 0.5;
    } else if (pose_name == "punch_extended") {
      // Full punch extension (fine-tuned)
      pose.left_shoulder_pitch = -0.9;
      pose.left_shoulder_roll = 0.2;
      pose.left_shoulder_yaw = -0.1;
      pose.left_elbow = -0.4;
      pose.left_wrist_roll = -0.5;
      pose.right_shoulder_pitch = -1.3;
      pose.right_shoulder_roll = -0.3;
      pose.right_shoulder_yaw = 0.0;
      pose.right_elbow = 0.9;
      pose.right_wrist_roll = -0.9;
    }
    // For "custom" or unknown names, return zero pose (default)
    
    return pose;
  }
  
  /**
   * @brief Load configuration from YAML file and detect changes
   * 
   * This function:
   * 1. Checks file modification timestamp (returns early if unchanged)
   * 2. Parses YAML configuration
   * 3. Detects pose name changes and loads predefined poses
   * 4. Detects individual joint angle adjustments
   * 5. Initiates smooth transitions for any changes
   * 
   * Called periodically (~100ms) from control loop to enable real-time editing.
   * Uses file timestamp comparison to avoid unnecessary parsing.
   */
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
      
      // Check if pose name changed
      std::string new_pose_name = config["pose_name"].as<std::string>(current_config_.current_pose_name);
      if (new_pose_name != current_config_.current_pose_name) {
        std::cout << "Switching from '" << current_config_.current_pose_name 
                  << "' to '" << new_pose_name << "'" << std::endl;
        
        // Store current pose as start pose for transition
        start_pose_ = current_config_.current_pose;
        
        // Load predefined pose or keep current if custom
        if (new_pose_name != "custom") {
          current_config_.current_pose = getPredefinedPose(new_pose_name);
          
          // Update the config file with the new pose values
          updateConfigFileWithPose(new_pose_name, current_config_.current_pose);
        }
        
        current_config_.current_pose_name = new_pose_name;
        
        // Start transition
        transitioning_ = true;
        transition_start_time_ = time_;
      }
      
      // Load transition time
      current_config_.transition_time = config["transition_time"].as<double>(current_config_.transition_time);
      
      // Load current pose adjustments
      if (config["current_pose"]) {
        auto pose = config["current_pose"];
        
        // Store old pose for smooth transition
        ArmPose old_pose = current_config_.current_pose;
        
        if (pose["left_arm"]) {
          auto left = pose["left_arm"];
          current_config_.current_pose.left_shoulder_pitch = left["shoulder_pitch"].as<double>(current_config_.current_pose.left_shoulder_pitch);
          current_config_.current_pose.left_shoulder_roll = left["shoulder_roll"].as<double>(current_config_.current_pose.left_shoulder_roll);
          current_config_.current_pose.left_shoulder_yaw = left["shoulder_yaw"].as<double>(current_config_.current_pose.left_shoulder_yaw);
          current_config_.current_pose.left_elbow = left["elbow"].as<double>(current_config_.current_pose.left_elbow);
          current_config_.current_pose.left_wrist_roll = left["wrist_roll"].as<double>(current_config_.current_pose.left_wrist_roll);
          current_config_.current_pose.left_wrist_pitch = left["wrist_pitch"].as<double>(current_config_.current_pose.left_wrist_pitch);
          current_config_.current_pose.left_wrist_yaw = left["wrist_yaw"].as<double>(current_config_.current_pose.left_wrist_yaw);
        }
        if (pose["right_arm"]) {
          auto right = pose["right_arm"];
          current_config_.current_pose.right_shoulder_pitch = right["shoulder_pitch"].as<double>(current_config_.current_pose.right_shoulder_pitch);
          current_config_.current_pose.right_shoulder_roll = right["shoulder_roll"].as<double>(current_config_.current_pose.right_shoulder_roll);
          current_config_.current_pose.right_shoulder_yaw = right["shoulder_yaw"].as<double>(current_config_.current_pose.right_shoulder_yaw);
          current_config_.current_pose.right_elbow = right["elbow"].as<double>(current_config_.current_pose.right_elbow);
          current_config_.current_pose.right_wrist_roll = right["wrist_roll"].as<double>(current_config_.current_pose.right_wrist_roll);
          current_config_.current_pose.right_wrist_pitch = right["wrist_pitch"].as<double>(current_config_.current_pose.right_wrist_pitch);
          current_config_.current_pose.right_wrist_yaw = right["wrist_yaw"].as<double>(current_config_.current_pose.right_wrist_yaw);
        }
        
        // If this is just a pose adjustment (not a pose switch), start a mini transition
        if (!transitioning_ && current_config_.current_pose_name != "switching") {
          // Check if any values actually changed
          bool changed = (old_pose.left_shoulder_pitch != current_config_.current_pose.left_shoulder_pitch ||
                         old_pose.left_shoulder_roll != current_config_.current_pose.left_shoulder_roll ||
                         old_pose.left_shoulder_yaw != current_config_.current_pose.left_shoulder_yaw ||
                         old_pose.left_elbow != current_config_.current_pose.left_elbow ||
                         old_pose.left_wrist_roll != current_config_.current_pose.left_wrist_roll ||
                         old_pose.left_wrist_pitch != current_config_.current_pose.left_wrist_pitch ||
                         old_pose.left_wrist_yaw != current_config_.current_pose.left_wrist_yaw ||
                         old_pose.right_shoulder_pitch != current_config_.current_pose.right_shoulder_pitch ||
                         old_pose.right_shoulder_roll != current_config_.current_pose.right_shoulder_roll ||
                         old_pose.right_shoulder_yaw != current_config_.current_pose.right_shoulder_yaw ||
                         old_pose.right_elbow != current_config_.current_pose.right_elbow ||
                         old_pose.right_wrist_roll != current_config_.current_pose.right_wrist_roll ||
                         old_pose.right_wrist_pitch != current_config_.current_pose.right_wrist_pitch ||
                         old_pose.right_wrist_yaw != current_config_.current_pose.right_wrist_yaw);
          
          if (changed) {
            start_pose_ = old_pose;
            transitioning_ = true;
            transition_start_time_ = time_;
          }
        }
      }
      
      std::cout << "✓ Configuration reloaded - Pose: " << current_config_.current_pose_name << std::endl;
      
    } catch (const std::exception& e) {
      std::cout << "Error loading config: " << e.what() << std::endl;
    }
  }
  
  /**
   * @brief Update YAML config file with new pose values
   * 
   * Used when switching to a predefined pose - writes the pose's
   * joint angles back to the config file so user can see and modify them.
   * 
   * @param pose_name Name of the pose (for logging)
   * @param pose ArmPose structure containing joint angles to write
   */
  void updateConfigFileWithPose(const std::string& pose_name, const ArmPose& pose) {
    try {
      YAML::Node config = YAML::LoadFile(config_file_path_);
      
      // Update pose values
      config["current_pose"]["left_arm"]["shoulder_pitch"] = pose.left_shoulder_pitch;
      config["current_pose"]["left_arm"]["shoulder_roll"] = pose.left_shoulder_roll;
      config["current_pose"]["left_arm"]["shoulder_yaw"] = pose.left_shoulder_yaw;
      config["current_pose"]["left_arm"]["elbow"] = pose.left_elbow;
      config["current_pose"]["left_arm"]["wrist_roll"] = pose.left_wrist_roll;
      config["current_pose"]["left_arm"]["wrist_pitch"] = pose.left_wrist_pitch;
      config["current_pose"]["left_arm"]["wrist_yaw"] = pose.left_wrist_yaw;
      
      config["current_pose"]["right_arm"]["shoulder_pitch"] = pose.right_shoulder_pitch;
      config["current_pose"]["right_arm"]["shoulder_roll"] = pose.right_shoulder_roll;
      config["current_pose"]["right_arm"]["shoulder_yaw"] = pose.right_shoulder_yaw;
      config["current_pose"]["right_arm"]["elbow"] = pose.right_elbow;
      config["current_pose"]["right_arm"]["wrist_roll"] = pose.right_wrist_roll;
      config["current_pose"]["right_arm"]["wrist_pitch"] = pose.right_wrist_pitch;
      config["current_pose"]["right_arm"]["wrist_yaw"] = pose.right_wrist_yaw;
      
      std::ofstream fout(config_file_path_);
      fout << config;
      
    } catch (const std::exception& e) {
      std::cout << "Error updating config file: " << e.what() << std::endl;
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

  /**
   * @brief Linear interpolation between two values
   * 
   * @param start Starting value
   * @param end Target value
   * @param ratio Interpolation factor (0.0 = start, 1.0 = end)
   * @return Interpolated value
   */
  double interpolate(double start, double end, double ratio) {
    return start + (end - start) * ratio;
  }

  /**
   * @brief Set motor command targets from ArmPose structure
   * 
   * Extracts joint angles from ArmPose and assigns them to the
   * appropriate motor command indices (15-28 for arms).
   * 
   * @param cmd Motor command structure to update
   * @param pose ArmPose containing target joint angles
   */
  void setArmTargets(MotorCommand& cmd, const ArmPose& pose) {
    cmd.q_target.at(LeftShoulderPitch) = pose.left_shoulder_pitch;
    cmd.q_target.at(LeftShoulderRoll) = pose.left_shoulder_roll;
    cmd.q_target.at(LeftShoulderYaw) = pose.left_shoulder_yaw;
    cmd.q_target.at(LeftElbow) = pose.left_elbow;
    cmd.q_target.at(LeftWristRoll) = pose.left_wrist_roll;
    cmd.q_target.at(LeftWristPitch) = pose.left_wrist_pitch;
    cmd.q_target.at(LeftWristYaw) = pose.left_wrist_yaw;
    
    cmd.q_target.at(RightShoulderPitch) = pose.right_shoulder_pitch;
    cmd.q_target.at(RightShoulderRoll) = pose.right_shoulder_roll;
    cmd.q_target.at(RightShoulderYaw) = pose.right_shoulder_yaw;
    cmd.q_target.at(RightElbow) = pose.right_elbow;
    cmd.q_target.at(RightWristRoll) = pose.right_wrist_roll;
    cmd.q_target.at(RightWristPitch) = pose.right_wrist_pitch;
    cmd.q_target.at(RightWristYaw) = pose.right_wrist_yaw;
  }

  /**
   * @brief Interpolate between two complete arm poses
   * 
   * Performs linear interpolation on all 14 arm joints simultaneously
   * to create smooth transitions between poses.
   * 
   * @param start Starting pose
   * @param end Target pose
   * @param ratio Interpolation factor (0.0 = start, 1.0 = end)
   * @return Interpolated ArmPose
   */
  ArmPose interpolatePose(const ArmPose& start, const ArmPose& end, double ratio) {
    ArmPose result;
    
    result.left_shoulder_pitch = interpolate(start.left_shoulder_pitch, end.left_shoulder_pitch, ratio);
    result.left_shoulder_roll = interpolate(start.left_shoulder_roll, end.left_shoulder_roll, ratio);
    result.left_shoulder_yaw = interpolate(start.left_shoulder_yaw, end.left_shoulder_yaw, ratio);
    result.left_elbow = interpolate(start.left_elbow, end.left_elbow, ratio);
    result.left_wrist_roll = interpolate(start.left_wrist_roll, end.left_wrist_roll, ratio);
    result.left_wrist_pitch = interpolate(start.left_wrist_pitch, end.left_wrist_pitch, ratio);
    result.left_wrist_yaw = interpolate(start.left_wrist_yaw, end.left_wrist_yaw, ratio);
    
    result.right_shoulder_pitch = interpolate(start.right_shoulder_pitch, end.right_shoulder_pitch, ratio);
    result.right_shoulder_roll = interpolate(start.right_shoulder_roll, end.right_shoulder_roll, ratio);
    result.right_shoulder_yaw = interpolate(start.right_shoulder_yaw, end.right_shoulder_yaw, ratio);
    result.right_elbow = interpolate(start.right_elbow, end.right_elbow, ratio);
    result.right_wrist_roll = interpolate(start.right_wrist_roll, end.right_wrist_roll, ratio);
    result.right_wrist_pitch = interpolate(start.right_wrist_pitch, end.right_wrist_pitch, ratio);
    result.right_wrist_yaw = interpolate(start.right_wrist_yaw, end.right_wrist_yaw, ratio);
    
    return result;
  }

  /**
   * @brief Main control loop - monitors config and commands robot
   * 
   * This function runs at 500Hz (2ms period) and:
   * 1. Checks for config file changes every ~100ms (50 cycles)
   * 2. Manages smooth transitions between poses
   * 3. Commands all motors with appropriate PD gains
   * 4. Keeps legs at zero position (only controls arms)
   * 
   * When transitioning:
   * - Interpolates between start and target poses
   * - Clamps interpolation ratio to [0, 1]
   * - Ends transition when ratio reaches 1.0
   * 
   * When holding:
   * - Maintains current target pose
   */
  void Control() {
    // Check for configuration changes every 50 control cycles (~100ms)
    static int config_check_counter = 0;
    if (++config_check_counter >= 50) {
      loadConfiguration();
      config_check_counter = 0;
    }
    
    MotorCommand motor_command_tmp;
    const std::shared_ptr<const MotorState> ms = motor_state_buffer_.GetData();

    if (ms) {
      time_ += control_dt_;
      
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
      
      ArmPose target_pose;
      
      if (transitioning_) {
        // Calculate transition progress
        double elapsed = time_ - transition_start_time_;
        double ratio = std::clamp(elapsed / current_config_.transition_time, 0.0, 1.0);
        
        target_pose = interpolatePose(start_pose_, current_config_.current_pose, ratio);
        
        if (ratio >= 1.0) {
          transitioning_ = false;
          std::cout << "Transition completed to pose: " << current_config_.current_pose_name << std::endl;
        }
      } else {
        // Hold current pose
        target_pose = current_config_.current_pose;
      }
      
      setArmTargets(motor_command_tmp, target_pose);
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

/**
 * @brief Main function - initializes pose editor and runs continuously
 * 
 * Program flow:
 * 1. Parse command-line arguments (network interface required)
 * 2. Initialize DDS communication
 * 3. Create MotionSwitcherClient and deactivate built-in motion services
 * 4. Create or load configuration file (current_pose.yaml)
 * 5. Set up publisher for commands and subscriber for state feedback
 * 6. Create control threads (command writer at 500Hz, control loop at 500Hz)
 * 7. Run continuously, monitoring config file for changes
 * 
 * User can edit current_pose.yaml at any time and robot will smoothly
 * transition to the new pose.
 * 
 * @param argc Number of command-line arguments
 * @param argv Array of command-line arguments:
 *   - argv[1]: Network interface (required, e.g., "eth0", "enp0s1")
 * 
 * @return 0 on successful completion (never returns in normal operation)
 */
int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: g1_pose_editor network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1PoseEditor editor(networkInterface);

  while (true) sleep(10);

  return 0;
}

