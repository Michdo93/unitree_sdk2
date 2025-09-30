#include <array>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>
#include <string>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

static const std::string kTopicArmSDK = "rt/arm_sdk";
static const std::string kTopicState = "rt/lowstate";
constexpr float kPi = 3.141592654;
constexpr float kPi_2 = 1.57079632;

enum JointIndex {
    // Left leg
    kLeftHipPitch = 0,
    kLeftHipRoll = 1,
    kLeftHipYaw = 2,
    kLeftKnee = 3,
    kLeftAnkle  = 4,
    kLeftAnkleRoll = 5,

    // Right leg
    kRightHipPitch = 6,
    kRightHipRoll = 7,
    kRightHipYaw = 8,
    kRightKnee = 9,
    kRightAnkle = 10,
    kRightAnkleRoll = 11,

    kWaistYaw = 12,
    kWaistRoll = 13,
    kWaistPitch = 14,

    // Left arm
    kLeftShoulderPitch = 15,
    kLeftShoulderRoll = 16,
    kLeftShoulderYaw = 17,
    kLeftElbowPitch = 18,
    kLeftElbowRoll = 19,
    kLeftWristPitch = 20,
    kLeftWristYaw = 21,
    
    // Right arm
    kRightShoulderPitch = 22,
    kRightShoulderRoll = 23,
    kRightShoulderYaw = 24,
    kRightElbowPitch = 25,
    kRightElbowRoll = 26,
    kRightWristPitch = 27,
    kRightWristYaw = 28,

    kNotUsedJoint = 29
};

// Joint names for debugging
const char* joint_names[] = {
    "LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbowPitch", "LeftElbowRoll",
    "RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbowPitch", "RightElbowRoll"
};

// Fight pose joint angles (in radians) - TUNABLE
struct FightPose {
  static float left_shoulder_pitch;
  static float left_shoulder_roll;
  static float left_shoulder_yaw;
  static float left_elbow;
  static float left_wrist_roll;
  static float left_wrist_pitch;
  static float left_wrist_yaw;
  
  static float right_shoulder_pitch;
  static float right_shoulder_roll;
  static float right_shoulder_yaw;
  static float right_elbow;
  static float right_wrist_roll;
  static float right_wrist_pitch;
  static float right_wrist_yaw;
};

// Initialize with default values
float FightPose::left_shoulder_pitch = -0.922f;
float FightPose::left_shoulder_roll = 0.235f;
float FightPose::left_shoulder_yaw = -0.102f;
float FightPose::left_elbow = -0.504f;
float FightPose::left_wrist_roll = -0.357f;
float FightPose::left_wrist_pitch = 0.0f;
float FightPose::left_wrist_yaw = 0.0f;

float FightPose::right_shoulder_pitch = -0.568f;
float FightPose::right_shoulder_roll = -0.150f;
float FightPose::right_shoulder_yaw = 0.109f;
float FightPose::right_elbow = -0.550f;
float FightPose::right_wrist_roll = 0.008f;
float FightPose::right_wrist_pitch = 0.0f;
float FightPose::right_wrist_yaw = 0.0f;

// Punch ready pose
struct PunchReadyPose {
  static float left_shoulder_pitch;
  static float left_shoulder_roll;
  static float left_shoulder_yaw;
  static float left_elbow;
  static float left_wrist_roll;
  static float left_wrist_pitch;
  static float left_wrist_yaw;
  
  static float right_shoulder_pitch;
  static float right_shoulder_roll;
  static float right_shoulder_yaw;
  static float right_elbow;
  static float right_wrist_roll;
  static float right_wrist_pitch;
  static float right_wrist_yaw;
};

float PunchReadyPose::left_shoulder_pitch = -0.925f;
float PunchReadyPose::left_shoulder_roll = 0.235f;
float PunchReadyPose::left_shoulder_yaw = -0.102f;
float PunchReadyPose::left_elbow = -0.504f;
float PunchReadyPose::left_wrist_roll = -0.357f;
float PunchReadyPose::left_wrist_pitch = 0.0f;
float PunchReadyPose::left_wrist_yaw = 0.0f;

float PunchReadyPose::right_shoulder_pitch = 1.101f;
float PunchReadyPose::right_shoulder_roll = -0.334f;
float PunchReadyPose::right_shoulder_yaw = 0.018f;
float PunchReadyPose::right_elbow = -0.722f;
float PunchReadyPose::right_wrist_roll = 0.815f;
float PunchReadyPose::right_wrist_pitch = 0.0f;
float PunchReadyPose::right_wrist_yaw = 0.0f;

// Punch pose
struct PunchPose {
  static float left_shoulder_pitch;
  static float left_shoulder_roll;
  static float left_shoulder_yaw;
  static float left_elbow;
  static float left_wrist_roll;
  static float left_wrist_pitch;
  static float left_wrist_yaw;
  
  static float right_shoulder_pitch;
  static float right_shoulder_roll;
  static float right_shoulder_yaw;
  static float right_elbow;
  static float right_wrist_roll;
  static float right_wrist_pitch;
  static float right_wrist_yaw;
};

float PunchPose::left_shoulder_pitch = -0.922f;
float PunchPose::left_shoulder_roll = 0.235f;
float PunchPose::left_shoulder_yaw = -0.102f;
float PunchPose::left_elbow = -0.504f;
float PunchPose::left_wrist_roll = -0.357f;
float PunchPose::left_wrist_pitch = 0.0f;
float PunchPose::left_wrist_yaw = 0.0f;

float PunchPose::right_shoulder_pitch = -1.547f;
float PunchPose::right_shoulder_roll = -0.263f;
float PunchPose::right_shoulder_yaw = 0.024f;
float PunchPose::right_elbow = 1.251f;
float PunchPose::right_wrist_roll = -1.233f;
float PunchPose::right_wrist_pitch = 0.0f;
float PunchPose::right_wrist_yaw = 0.0f;

void print_usage(const char* prog_name) {
    std::cout << "Usage: " << prog_name << " <network_interface> [options]" << std::endl;
    std::cout << "\nOptions:" << std::endl;
    std::cout << "  --velocity <value>     Max joint velocity (rad/s) [default: 2.0]" << std::endl;
    std::cout << "  --multiplier <value>   Angle multiplier for exaggeration [default: 1.0]" << std::endl;
    std::cout << "  --stage1-time <sec>    Stage 1 duration [default: 3.0]" << std::endl;
    std::cout << "  --stage2-time <sec>    Stage 2 duration [default: 2.0]" << std::endl;
    std::cout << "  --stage3-time <sec>    Stage 3 duration [default: 1.5]" << std::endl;
    std::cout << "  --stage4-time <sec>    Stage 4 duration [default: 2.5]" << std::endl;
    std::cout << "  --pause-time <sec>     Pause duration [default: 1.0]" << std::endl;
    std::cout << "  --cycles <num>         Number of cycles [default: 3]" << std::endl;
    std::cout << "  --threshold <rad>      Pose reached threshold [default: 0.05]" << std::endl;
    std::cout << "  --vel-threshold <rad/s> Velocity threshold for settled [default: 0.02]" << std::endl;
    std::cout << "  --settle-time <sec>    Time to confirm settled [default: 0.3]" << std::endl;
    std::cout << "  --debug                Print joint positions" << std::endl;
    std::cout << "\nExample:" << std::endl;
    std::cout << "  " << prog_name << " eth0 --velocity 3.0 --multiplier 1.2" << std::endl;
}


// Helper function to check if current position is close enough to target
bool is_pose_reached(const std::array<float, 10>& current, const std::array<float, 10>& target, float threshold = 0.05f) {
  for (size_t i = 0; i < current.size(); ++i) {
    if (std::abs(current[i] - target[i]) > threshold) {
      return false;
    }
  }
  return true;
}

// Helper function to check if joints have stopped moving (settled)
bool is_settled(const std::array<float, 10>& velocities, float vel_threshold = 0.02f) {
  for (size_t i = 0; i < velocities.size(); ++i) {
    if (std::abs(velocities[i]) > vel_threshold) {
      return false;
    }
  }
  return true;
}

// Helper function to get actual joint positions from state message
std::array<float, 10> get_actual_joint_positions(const unitree_hg::msg::dds_::LowState_& state_msg,
                                                   const std::array<JointIndex, 10>& arm_joints) {

  std::array<float, 10> actual_pos;
  for (size_t i = 0; i < arm_joints.size(); ++i) {
    actual_pos[i] = state_msg.motor_state().at(arm_joints[i]).q();
  }
  return actual_pos;
}

// Helper function to get actual joint velocities from state message
std::array<float, 10> get_actual_joint_velocities(const unitree_hg::msg::dds_::LowState_& state_msg,
                                                    const std::array<JointIndex, 10>& arm_joints) {

  std::array<float, 10> actual_vel;
  for (size_t i = 0; i < arm_joints.size(); ++i) {
    actual_vel[i] = state_msg.motor_state().at(arm_joints[i]).dq();
  }
  return actual_vel;
}

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    print_usage(argv[0]);
    exit(-1);
  }

  // Parse arguments
  std::string network_interface = argv[1];
  float max_joint_velocity = 2.0f;
  float angle_multiplier = 1.0f;
  float stage1_duration = 3.0f;
  float stage2_duration = 2.0f;
  float stage3_duration = 1.5f;
  float stage4_duration = 2.5f;
  float pause_duration = 1.0f;
  int num_cycles = 3;
  float pose_threshold = 0.05f;  // Radians (~2.86 degrees)
  float vel_threshold = 0.02f;   // rad/s for detecting settled state
  float settle_time = 0.3f;      // Seconds to confirm settled
  bool debug = false;

  for (int i = 2; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--velocity" && i + 1 < argc) {
      max_joint_velocity = std::stof(argv[++i]);
    } else if (arg == "--multiplier" && i + 1 < argc) {
      angle_multiplier = std::stof(argv[++i]);
    } else if (arg == "--stage1-time" && i + 1 < argc) {
      stage1_duration = std::stof(argv[++i]);
    } else if (arg == "--stage2-time" && i + 1 < argc) {
      stage2_duration = std::stof(argv[++i]);
    } else if (arg == "--stage3-time" && i + 1 < argc) {
      stage3_duration = std::stof(argv[++i]);
    } else if (arg == "--stage4-time" && i + 1 < argc) {
      stage4_duration = std::stof(argv[++i]);
    } else if (arg == "--pause-time" && i + 1 < argc) {
      pause_duration = std::stof(argv[++i]);
    } else if (arg == "--cycles" && i + 1 < argc) {
      num_cycles = std::stoi(argv[++i]);
    } else if (arg == "--threshold" && i + 1 < argc) {
      pose_threshold = std::stof(argv[++i]);
    } else if (arg == "--vel-threshold" && i + 1 < argc) {
      vel_threshold = std::stof(argv[++i]);
    } else if (arg == "--settle-time" && i + 1 < argc) {
      settle_time = std::stof(argv[++i]);
    } else if (arg == "--debug") {
      debug = true;
    } else if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      exit(0);
    }
  }

  // Apply angle multiplier to make movements more exaggerated
  if (angle_multiplier != 1.0f) {
    FightPose::left_shoulder_pitch *= angle_multiplier;
    FightPose::left_shoulder_roll *= angle_multiplier;
    FightPose::left_elbow *= angle_multiplier;
    FightPose::left_wrist_roll *= angle_multiplier;
    FightPose::right_shoulder_pitch *= angle_multiplier;
    FightPose::right_shoulder_roll *= angle_multiplier;
    FightPose::right_elbow *= angle_multiplier;
    FightPose::right_wrist_roll *= angle_multiplier;
    
    PunchReadyPose::right_shoulder_pitch *= angle_multiplier;
    PunchReadyPose::right_shoulder_roll *= angle_multiplier;
    PunchReadyPose::right_elbow *= angle_multiplier;
    
    PunchPose::right_shoulder_pitch *= angle_multiplier;
    PunchPose::right_shoulder_roll *= angle_multiplier;
    PunchPose::right_elbow *= angle_multiplier;
    PunchPose::right_wrist_roll *= angle_multiplier;
  }

  std::cout << "\n=== Configuration ===" << std::endl;
  std::cout << "Network: " << network_interface << std::endl;
  std::cout << "Max velocity: " << max_joint_velocity << " rad/s" << std::endl;
  std::cout << "Angle multiplier: " << angle_multiplier << std::endl;
  std::cout << "Pose threshold: " << pose_threshold << " rad (" << (pose_threshold * 180.0f / kPi) << " deg)" << std::endl;
  std::cout << "Velocity threshold: " << vel_threshold << " rad/s" << std::endl;
  std::cout << "Settle time: " << settle_time << " s" << std::endl;
  std::cout << "Stage durations: " << stage1_duration << "s, " 
            << stage2_duration << "s, " << stage3_duration << "s, " 
            << stage4_duration << "s, pause: " << pause_duration << "s" << std::endl;
  std::cout << "Cycles: " << num_cycles << std::endl;
  std::cout << "=====================\n" << std::endl;

  unitree::robot::ChannelFactory::Instance()->Init(0, network_interface.c_str());

  unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_>
      arm_sdk_publisher;
  unitree_hg::msg::dds_::LowCmd_ msg;

  arm_sdk_publisher.reset(
      new unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(
          kTopicArmSDK));
  arm_sdk_publisher->InitChannel();

  unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_>
      low_state_subscriber;

  unitree_hg::msg::dds_::LowState_ state_msg;
  low_state_subscriber.reset(
      new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(
          kTopicState));
  low_state_subscriber->InitChannel([&](const void *msg) {
        auto s = ( const unitree_hg::msg::dds_::LowState_* )msg;
        memcpy( &state_msg, s, sizeof( unitree_hg::msg::dds_::LowState_ ) );
  }, 1);

  std::array<JointIndex, 10> arm_joints = {
      JointIndex::kLeftShoulderPitch,  JointIndex::kLeftShoulderRoll,
      JointIndex::kLeftShoulderYaw,    JointIndex::kLeftElbowPitch,
      JointIndex::kLeftElbowRoll,
      JointIndex::kRightShoulderPitch, JointIndex::kRightShoulderRoll,
      JointIndex::kRightShoulderYaw,   JointIndex::kRightElbowPitch,
      JointIndex::kRightElbowRoll};

  float weight = 0.f;
  float weight_rate = 0.2f;

  float kp = 60.f;
  float kd = 1.5f;
  float dq = 0.f;
  float tau_ff = 0.f;

  float control_dt = 0.02f;

  float delta_weight = weight_rate * control_dt;
  float max_joint_delta = max_joint_velocity * control_dt;
  auto sleep_time =
      std::chrono::milliseconds(static_cast<int>(control_dt / 0.001f));

  int settle_steps = static_cast<int>(settle_time / control_dt);

  std::cout << "Max joint delta per step: " << max_joint_delta << " rad" << std::endl;
  std::cout << "(A joint can move " << max_joint_delta * 50 << " rad in 1 second)" << std::endl;
  std::cout << "Settle confirmation steps: " << settle_steps << "\n" << std::endl;

  std::array<float, 10> init_pos{0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  // Create target position arrays
  std::array<float, 10> fight_pose_target = {
      FightPose::left_shoulder_pitch, FightPose::left_shoulder_roll,
      FightPose::left_shoulder_yaw, FightPose::left_elbow,
      FightPose::left_wrist_roll,
      FightPose::right_shoulder_pitch, FightPose::right_shoulder_roll,
      FightPose::right_shoulder_yaw, FightPose::right_elbow,
      FightPose::right_wrist_roll};

  std::array<float, 10> punch_ready_target = {
      PunchReadyPose::left_shoulder_pitch, PunchReadyPose::left_shoulder_roll,
      PunchReadyPose::left_shoulder_yaw, PunchReadyPose::left_elbow,
      PunchReadyPose::left_wrist_roll,
      PunchReadyPose::right_shoulder_pitch, PunchReadyPose::right_shoulder_roll,
      PunchReadyPose::right_shoulder_yaw, PunchReadyPose::right_elbow,
      PunchReadyPose::right_wrist_roll};

  std::array<float, 10> punch_pose_target = {
      PunchPose::left_shoulder_pitch, PunchPose::left_shoulder_roll,
      PunchPose::left_shoulder_yaw, PunchPose::left_elbow,
      PunchPose::left_wrist_roll,
      PunchPose::right_shoulder_pitch, PunchPose::right_shoulder_roll,
      PunchPose::right_shoulder_yaw, PunchPose::right_elbow,
      PunchPose::right_wrist_roll};

  std::cout << "Press ENTER to init arms ..." << std::endl;
  std::cin.get();

  // Get current joint position
  std::array<float, 10> current_jpos{};
  std::cout << "Current joint position: ";
  for (int i = 0; i < arm_joints.size(); ++i) {
    current_jpos.at(i) = state_msg.motor_state().at(arm_joints.at(i)).q();
    std::cout << current_jpos.at(i) << " ";
  }
  std::cout << std::endl;

  // Initialize arms
  std::cout << "Initializing arms ..." << std::endl;
  float init_time = 2.0f;
  int init_time_steps = static_cast<int>(init_time / control_dt);

  for (int i = 0; i < init_time_steps; ++i) {
    weight = std::min(weight + delta_weight, 1.0f);
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
    float phase = 1.0f * i / init_time_steps;

    for (int j = 0; j < init_pos.size(); ++j) {
      msg.motor_cmd().at(arm_joints.at(j)).q(init_pos.at(j) * phase + current_jpos.at(j) * (1 - phase));
      msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
      msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
      msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
      msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
    }

    arm_sdk_publisher->Write(msg);
    std::this_thread::sleep_for(sleep_time);
  }

  std::cout << "Done!" << std::endl;

  std::cout << "Press ENTER to start fight sequence ..." << std::endl;
  std::cin.get();

  std::cout << "Starting fight sequence!" << std::endl;
  std::cout << "Sequence: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard (repeats)" << std::endl;

  std::array<float, 10> current_jpos_des{};
  
  // Control sequence with ACTUAL pose completion checking
  std::cout << "\n=== Starting pose-based control sequence ===" << std::endl;
  std::cout << "NOTE: Checking ACTUAL joint positions AND velocities" << std::endl;
  std::cout << "Motion completes when: pose reached OR robot has settled" << std::endl;
  
  int cycle = 0;
  while (cycle < num_cycles) {
    std::cout << "\n--- Cycle " << (cycle + 1) << "/" << num_cycles << " ---" << std::endl;
    
    // Stage 1: Move to fight pose
    std::cout << "[Stage 1] Moving to fight guard pose..." << std::endl;
    bool stage1_reached = false;
    int stage1_timeout = static_cast<int>(10.0f / control_dt); // 10 second timeout
    int stage1_steps = 0;
    int settled_count = 0;
    
    while (!stage1_reached && stage1_steps < stage1_timeout) {
      // Update commanded position
      for (int j = 0; j < init_pos.size(); ++j) {
        current_jpos_des.at(j) +=
            std::clamp(fight_pose_target.at(j) - current_jpos_des.at(j),
                       -max_joint_delta, max_joint_delta);
      }
      
      // Send commands
      for (int j = 0; j < init_pos.size(); ++j) {
        msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
        msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
        msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
        msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
        msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
      }
      
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
      
      // Check ACTUAL joint positions and velocities
      std::array<float, 10> actual_pos = get_actual_joint_positions(state_msg, arm_joints);
      std::array<float, 10> actual_vel = get_actual_joint_velocities(state_msg, arm_joints);
      
      bool reached = is_pose_reached(actual_pos, fight_pose_target, pose_threshold);
      bool settled = is_settled(actual_vel, vel_threshold);
      
      if (reached) {
        stage1_reached = true;
      } else if (settled) {
        settled_count++;
        if (settled_count >= settle_steps) {
          stage1_reached = true;
        }
      } else {
        settled_count = 0;
      }
      
      stage1_steps++;
      
      if (debug && stage1_steps % 25 == 0) {
        std::cout << "  Pos error: ";
        for (int j = 0; j < 10; ++j) {
          std::cout << std::abs(actual_pos[j] - fight_pose_target[j]) << " ";
        }
        std::cout << "\n  Velocities: ";
        for (int j = 0; j < 10; ++j) {
          std::cout << actual_vel[j] << " ";
        }
        std::cout << std::endl;
      }
    }
    
    if (stage1_reached) {
      std::cout << "  -> Completed in " << (stage1_steps * control_dt) << " seconds";
      if (settled_count >= settle_steps) {
        std::cout << " (settled at current position)" << std::endl;
      } else {
        std::cout << " (reached target)" << std::endl;
      }
    } else {
      std::cout << "  -> TIMEOUT after " << (stage1_steps * control_dt) << " seconds" << std::endl;
    }
    
    // Hold pose briefly
    for (int i = 0; i < static_cast<int>(0.5f / control_dt); ++i) {
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
    }
    
    // Stage 2: Move to punch ready
    std::cout << "[Stage 2] Moving to punch ready pose..." << std::endl;
    bool stage2_reached = false;
    int stage2_timeout = static_cast<int>(10.0f / control_dt);
    int stage2_steps = 0;
    settled_count = 0;
    
    while (!stage2_reached && stage2_steps < stage2_timeout) {
      for (int j = 0; j < init_pos.size(); ++j) {
        current_jpos_des.at(j) +=
            std::clamp(punch_ready_target.at(j) - current_jpos_des.at(j),
                       -max_joint_delta, max_joint_delta);
      }
      
      for (int j = 0; j < init_pos.size(); ++j) {
        msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
        msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
        msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
        msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
        msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
      }
      
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
      
      std::array<float, 10> actual_pos = get_actual_joint_positions(state_msg, arm_joints);
      std::array<float, 10> actual_vel = get_actual_joint_velocities(state_msg, arm_joints);
      
      bool reached = is_pose_reached(actual_pos, punch_ready_target, pose_threshold);
      bool settled = is_settled(actual_vel, vel_threshold);
      
      if (reached) {
        stage2_reached = true;
      } else if (settled) {
        settled_count++;
        if (settled_count >= settle_steps) {
          stage2_reached = true;
        }
      } else {
        settled_count = 0;
      }
      
      stage2_steps++;
    }
    
    if (stage2_reached) {
      std::cout << "  -> Completed in " << (stage2_steps * control_dt) << " seconds";
      if (settled_count >= settle_steps) {
        std::cout << " (settled at current position)" << std::endl;
      } else {
        std::cout << " (reached target)" << std::endl;
      }
    } else {
      std::cout << "  -> TIMEOUT after " << (stage2_steps * control_dt) << " seconds" << std::endl;
    }
    
    // Hold pose briefly
    for (int i = 0; i < static_cast<int>(0.5f / control_dt); ++i) {
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
    }
    
    // Stage 3: Throw punch
    std::cout << "[Stage 3] Throwing punch (extended)..." << std::endl;
    bool stage3_reached = false;
    int stage3_timeout = static_cast<int>(10.0f / control_dt);
    int stage3_steps = 0;
    settled_count = 0;
    
    while (!stage3_reached && stage3_steps < stage3_timeout) {
      for (int j = 0; j < init_pos.size(); ++j) {
        current_jpos_des.at(j) +=
            std::clamp(punch_pose_target.at(j) - current_jpos_des.at(j),
                       -max_joint_delta, max_joint_delta);
      }
      
      for (int j = 0; j < init_pos.size(); ++j) {
        msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
        msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
        msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
        msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
        msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
      }
      
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
      
      std::array<float, 10> actual_pos = get_actual_joint_positions(state_msg, arm_joints);
      std::array<float, 10> actual_vel = get_actual_joint_velocities(state_msg, arm_joints);
      
      bool reached = is_pose_reached(actual_pos, punch_pose_target, pose_threshold);
      bool settled = is_settled(actual_vel, vel_threshold);
      
      if (reached) {
        stage3_reached = true;
      } else if (settled) {
        settled_count++;
        if (settled_count >= settle_steps) {
          stage3_reached = true;
        }
      } else {
        settled_count = 0;
      }
      
      stage3_steps++;
    }
    
    if (stage3_reached) {
      std::cout << "  -> Completed in " << (stage3_steps * control_dt) << " seconds";
      if (settled_count >= settle_steps) {
        std::cout << " (settled at current position)" << std::endl;
      } else {
        std::cout << " (reached target)" << std::endl;
      }
    } else {
      std::cout << "  -> TIMEOUT after " << (stage3_steps * control_dt) << " seconds" << std::endl;
    }
    
    // Hold pose briefly
    for (int i = 0; i < static_cast<int>(0.5f / control_dt); ++i) {
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
    }
    
    // Stage 4: Return to fight pose
    std::cout << "[Stage 4] Returning to fight guard pose..." << std::endl;
    bool stage4_reached = false;
    int stage4_timeout = static_cast<int>(10.0f / control_dt);
    int stage4_steps = 0;
    settled_count = 0;
    
    while (!stage4_reached && stage4_steps < stage4_timeout) {
      for (int j = 0; j < init_pos.size(); ++j) {
        current_jpos_des.at(j) +=
            std::clamp(fight_pose_target.at(j) - current_jpos_des.at(j),
                       -max_joint_delta, max_joint_delta);
      }
      
      for (int j = 0; j < init_pos.size(); ++j) {
        msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
        msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
        msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
        msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
        msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
      }
      
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
      
      std::array<float, 10> actual_pos = get_actual_joint_positions(state_msg, arm_joints);
      std::array<float, 10> actual_vel = get_actual_joint_velocities(state_msg, arm_joints);
      
      bool reached = is_pose_reached(actual_pos, fight_pose_target, pose_threshold);
      bool settled = is_settled(actual_vel, vel_threshold);
      
      if (reached) {
        stage4_reached = true;
      } else if (settled) {
        settled_count++;
        if (settled_count >= settle_steps) {
          stage4_reached = true;
        }
      } else {
        settled_count = 0;
      }
      
      stage4_steps++;
    }
    
    if (stage4_reached) {
      std::cout << "  -> Completed in " << (stage4_steps * control_dt) << " seconds";
      if (settled_count >= settle_steps) {
        std::cout << " (settled at current position)" << std::endl;
      } else {
        std::cout << " (reached target)" << std::endl;
      }
    } else {
      std::cout << "  -> TIMEOUT after " << (stage4_steps * control_dt) << " seconds" << std::endl;
    }
    
    // Pause
    std::cout << "[Stage 5] Pause in fight guard pose..." << std::endl;
    for (int i = 0; i < static_cast<int>(pause_duration / control_dt); ++i) {
      arm_sdk_publisher->Write(msg);
      std::this_thread::sleep_for(sleep_time);
    }
    
    cycle++;
  }
  
  // Return to init position
  std::cout << "\nReturning to init position..." << std::endl;
  int return_steps = static_cast<int>(2.0f / control_dt);
  
  for (int i = 0; i < return_steps; ++i) {
    for (int j = 0; j < init_pos.size(); ++j) {
      current_jpos_des.at(j) +=
          std::clamp(init_pos.at(j) - current_jpos_des.at(j), -max_joint_delta,
                     max_joint_delta);
    }

    for (int j = 0; j < init_pos.size(); ++j) {
      msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
      msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
      msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
      msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
      msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
    }

    arm_sdk_publisher->Write(msg);
    std::this_thread::sleep_for(sleep_time);
  }

  // Stop control
  std::cout << "Stopping arm ctrl ..." << std::endl;
  float stop_time = 2.0f;
  int stop_time_steps = static_cast<int>(stop_time / control_dt);

  for (int i = 0; i < stop_time_steps; ++i) {
    weight -= delta_weight;
    weight = std::clamp(weight, 0.f, 1.f);
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
    arm_sdk_publisher->Write(msg);
    std::this_thread::sleep_for(sleep_time);
  }

  msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(0);
  arm_sdk_publisher->Write(msg);
  
  std::cout << "Done!" << std::endl;

  return 0;
}
