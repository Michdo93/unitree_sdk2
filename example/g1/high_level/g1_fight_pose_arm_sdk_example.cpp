#include <array>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>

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

// Fight pose joint angles (in radians)
struct FightPose {
  // Left arm - defensive guard position
  static constexpr float left_shoulder_pitch = -0.922f;
  static constexpr float left_shoulder_roll = 0.235f;
  static constexpr float left_shoulder_yaw = -0.102f;
  static constexpr float left_elbow = -0.504f;
  static constexpr float left_wrist_roll = -0.357f;
  static constexpr float left_wrist_pitch = 0.0f;
  static constexpr float left_wrist_yaw = 0.0f;
  
  // Right arm - ready to punch position
  static constexpr float right_shoulder_pitch = -0.568f;
  static constexpr float right_shoulder_roll = -0.150f;
  static constexpr float right_shoulder_yaw = 0.109f;
  static constexpr float right_elbow = -0.550f;
  static constexpr float right_wrist_roll = 0.008f;
  static constexpr float right_wrist_pitch = 0.0f;
  static constexpr float right_wrist_yaw = 0.0f;
};

// Punch ready pose (pre-punch position)
struct PunchReadyPose {
  // Left arm - defensive guard position
  static constexpr float left_shoulder_pitch = -0.925f;
  static constexpr float left_shoulder_roll = 0.235f;
  static constexpr float left_shoulder_yaw = -0.102f;
  static constexpr float left_elbow = -0.504f;
  static constexpr float left_wrist_roll = -0.357f;
  static constexpr float left_wrist_pitch = 0.0f;
  static constexpr float left_wrist_yaw = 0.0f;
  
  // Right arm - ready to punch position
  static constexpr float right_shoulder_pitch = 1.101f;
  static constexpr float right_shoulder_roll = -0.334f;
  static constexpr float right_shoulder_yaw = 0.018f;
  static constexpr float right_elbow = -0.722f;
  static constexpr float right_wrist_roll = 0.815f;
  static constexpr float right_wrist_pitch = 0.0f;
  static constexpr float right_wrist_yaw = 0.0f;
};

// Punch pose joint angles (extending right arm)
struct PunchPose {
  // Left arm stays in guard position
  static constexpr float left_shoulder_pitch = FightPose::left_shoulder_pitch;
  static constexpr float left_shoulder_roll = FightPose::left_shoulder_roll;
  static constexpr float left_shoulder_yaw = FightPose::left_shoulder_yaw;
  static constexpr float left_elbow = FightPose::left_elbow;
  static constexpr float left_wrist_roll = FightPose::left_wrist_roll;
  static constexpr float left_wrist_pitch = FightPose::left_wrist_pitch;
  static constexpr float left_wrist_yaw = FightPose::left_wrist_yaw;
  
  // Right arm - extended punch
  static constexpr float right_shoulder_pitch = -1.547f;
  static constexpr float right_shoulder_roll = -0.263f;
  static constexpr float right_shoulder_yaw = 0.024f;
  static constexpr float right_elbow = 1.251f;
  static constexpr float right_wrist_roll = -1.233f;
  static constexpr float right_wrist_pitch = 0.0f;
  static constexpr float right_wrist_yaw = 0.0f;
};

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
    exit(-1);
  }

  unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);

  unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_>
      arm_sdk_publisher;
  unitree_hg::msg::dds_::LowCmd_ msg;

  arm_sdk_publisher.reset(
      new unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(
          kTopicArmSDK));
  arm_sdk_publisher->InitChannel();

  unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_>
      low_state_subscriber;

  // create subscriber
  unitree_hg::msg::dds_::LowState_ state_msg;
  low_state_subscriber.reset(
      new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(
          kTopicState));
  low_state_subscriber->InitChannel([&](const void *msg) {
        auto s = ( const unitree_hg::msg::dds_::LowState_* )msg;
        memcpy( &state_msg, s, sizeof( unitree_hg::msg::dds_::LowState_ ) );
  }, 1);

  std::array<JointIndex, 14> arm_joints = {
      JointIndex::kLeftShoulderPitch,  JointIndex::kLeftShoulderRoll,
      JointIndex::kLeftShoulderYaw,    JointIndex::kLeftElbowPitch,
      JointIndex::kLeftElbowRoll,      JointIndex::kLeftWristPitch,
      JointIndex::kLeftWristYaw,
      JointIndex::kRightShoulderPitch, JointIndex::kRightShoulderRoll,
      JointIndex::kRightShoulderYaw,   JointIndex::kRightElbowPitch,
      JointIndex::kRightElbowRoll,     JointIndex::kRightWristPitch,
      JointIndex::kRightWristYaw};

  float weight = 0.f;
  float weight_rate = 0.2f;

  float kp = 60.f;
  float kd = 1.5f;
  float dq = 0.f;
  float tau_ff = 0.f;

  float control_dt = 0.02f;
  float max_joint_velocity = 0.5f;

  float delta_weight = weight_rate * control_dt;
  float max_joint_delta = max_joint_velocity * control_dt;
  auto sleep_time =
      std::chrono::milliseconds(static_cast<int>(control_dt / 0.001f));

  std::array<float, 14> init_pos{0, 0, 0, 0, 0, 0, 0,
                                 0, 0, 0, 0, 0, 0, 0};

  // Fight pose target positions
  std::array<float, 14> fight_pose_target = {
      FightPose::left_shoulder_pitch, FightPose::left_shoulder_roll,
      FightPose::left_shoulder_yaw, FightPose::left_elbow,
      FightPose::left_wrist_roll, FightPose::left_wrist_pitch,
      FightPose::left_wrist_yaw,
      FightPose::right_shoulder_pitch, FightPose::right_shoulder_roll,
      FightPose::right_shoulder_yaw, FightPose::right_elbow,
      FightPose::right_wrist_roll, FightPose::right_wrist_pitch,
      FightPose::right_wrist_yaw};

  // Punch ready pose target positions
  std::array<float, 14> punch_ready_target = {
      PunchReadyPose::left_shoulder_pitch, PunchReadyPose::left_shoulder_roll,
      PunchReadyPose::left_shoulder_yaw, PunchReadyPose::left_elbow,
      PunchReadyPose::left_wrist_roll, PunchReadyPose::left_wrist_pitch,
      PunchReadyPose::left_wrist_yaw,
      PunchReadyPose::right_shoulder_pitch, PunchReadyPose::right_shoulder_roll,
      PunchReadyPose::right_shoulder_yaw, PunchReadyPose::right_elbow,
      PunchReadyPose::right_wrist_roll, PunchReadyPose::right_wrist_pitch,
      PunchReadyPose::right_wrist_yaw};

  // Punch pose target positions
  std::array<float, 14> punch_pose_target = {
      PunchPose::left_shoulder_pitch, PunchPose::left_shoulder_roll,
      PunchPose::left_shoulder_yaw, PunchPose::left_elbow,
      PunchPose::left_wrist_roll, PunchPose::left_wrist_pitch,
      PunchPose::left_wrist_yaw,
      PunchPose::right_shoulder_pitch, PunchPose::right_shoulder_roll,
      PunchPose::right_shoulder_yaw, PunchPose::right_elbow,
      PunchPose::right_wrist_roll, PunchPose::right_wrist_pitch,
      PunchPose::right_wrist_yaw};

  // wait for init
  std::cout << "Press ENTER to init arms ..." << std::endl;
  std::cin.get();

  // get current joint position
  std::array<float, 14> current_jpos{};
  std::cout << "Current joint position: ";
  for (int i = 0; i < arm_joints.size(); ++i) {
    current_jpos.at(i) = state_msg.motor_state().at(arm_joints.at(i)).q();
    std::cout << current_jpos.at(i) << " ";
  }
  std::cout << std::endl;

  // set init pos
  std::cout << "Initializing arms ..." << std::endl;
  float init_time = 2.0f;
  int init_time_steps = static_cast<int>(init_time / control_dt);

  for (int i = 0; i < init_time_steps; ++i) {
    // set weight
    weight = std::min(weight + delta_weight, 1.0f);
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
    float phase = 1.0f * i / init_time_steps;

    // set control joints
    for (int j = 0; j < init_pos.size(); ++j) {
      msg.motor_cmd().at(arm_joints.at(j)).q(init_pos.at(j) * phase + current_jpos.at(j) * (1 - phase));
      msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
      msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
      msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
      msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
    }

    // send dds msg
    arm_sdk_publisher->Write(msg);

    // sleep
    std::this_thread::sleep_for(sleep_time);
  }

  std::cout << "Done!" << std::endl;

  // wait for control
  std::cout << "Press ENTER to start fight sequence ..." << std::endl;
  std::cin.get();

  // start control
  std::cout << "Starting fight sequence!" << std::endl;
  std::cout << "Sequence: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard (repeats)" << std::endl;

  std::array<float, 14> current_jpos_des{};
  
  // Movement durations
  float stage1_duration = 2.0f;  // Move to fight pose
  float stage2_duration = 1.5f;  // Move to punch ready
  float stage3_duration = 0.8f;  // Throw punch
  float stage4_duration = 1.5f;  // Return to fight pose
  float pause_duration = 1.0f;   // Pause between cycles
  
  float total_cycle_time = stage1_duration + stage2_duration + stage3_duration + stage4_duration + pause_duration;
  
  // Run for multiple cycles
  int num_cycles = 3;
  float total_time = num_cycles * total_cycle_time;
  int total_steps = static_cast<int>(total_time / control_dt);
  
  for (int step = 0; step < total_steps; ++step) {
    float time = step * control_dt;
    float cycle_time = fmod(time, total_cycle_time);
    
    std::array<float, 14> target_pos;
    
    if (cycle_time < stage1_duration) {
      // Stage 1: Move to fight pose
      target_pos = fight_pose_target;
      if (step % 50 == 0) {
        std::cout << "Stage 1: Moving to fight guard pose..." << std::endl;
      }
    } else if (cycle_time < stage1_duration + stage2_duration) {
      // Stage 2: Move to punch ready
      target_pos = punch_ready_target;
      if (step % 50 == 0) {
        std::cout << "Stage 2: Moving to punch ready pose..." << std::endl;
      }
    } else if (cycle_time < stage1_duration + stage2_duration + stage3_duration) {
      // Stage 3: Throw punch
      target_pos = punch_pose_target;
      if (step % 50 == 0) {
        std::cout << "Stage 3: Throwing punch (extended)..." << std::endl;
      }
    } else if (cycle_time < stage1_duration + stage2_duration + stage3_duration + stage4_duration) {
      // Stage 4: Return to fight pose
      target_pos = fight_pose_target;
      if (step % 50 == 0) {
        std::cout << "Stage 4: Returning to fight guard pose..." << std::endl;
      }
    } else {
      // Stage 5: Pause
      target_pos = fight_pose_target;
      if (step % 50 == 0) {
        std::cout << "Stage 5: Pause in fight guard pose..." << std::endl;
      }
    }
    
    // Update jpos des with velocity limiting
    for (int j = 0; j < init_pos.size(); ++j) {
      current_jpos_des.at(j) +=
          std::clamp(target_pos.at(j) - current_jpos_des.at(j),
                     -max_joint_delta, max_joint_delta);
    }

    // set control joints
    for (int j = 0; j < init_pos.size(); ++j) {
      msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
      msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
      msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
      msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
      msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
    }

    // send dds msg
    arm_sdk_publisher->Write(msg);

    // sleep
    std::this_thread::sleep_for(sleep_time);
  }

  // Return to init position
  std::cout << "Returning to init position..." << std::endl;
  int return_steps = static_cast<int>(2.0f / control_dt);
  
  for (int i = 0; i < return_steps; ++i) {
    // update jpos des
    for (int j = 0; j < init_pos.size(); ++j) {
      current_jpos_des.at(j) +=
          std::clamp(init_pos.at(j) - current_jpos_des.at(j), -max_joint_delta,
                     max_joint_delta);
    }

    // set control joints
    for (int j = 0; j < init_pos.size(); ++j) {
      msg.motor_cmd().at(arm_joints.at(j)).q(current_jpos_des.at(j));
      msg.motor_cmd().at(arm_joints.at(j)).dq(dq);
      msg.motor_cmd().at(arm_joints.at(j)).kp(kp);
      msg.motor_cmd().at(arm_joints.at(j)).kd(kd);
      msg.motor_cmd().at(arm_joints.at(j)).tau(tau_ff);
    }

    // send dds msg
    arm_sdk_publisher->Write(msg);

    // sleep
    std::this_thread::sleep_for(sleep_time);
  }

  // stop control
  std::cout << "Stopping arm ctrl ..." << std::endl;
  float stop_time = 2.0f;
  int stop_time_steps = static_cast<int>(stop_time / control_dt);

  for (int i = 0; i < stop_time_steps; ++i) {
    // decrease weight
    weight -= delta_weight;
    weight = std::clamp(weight, 0.f, 1.f);

    // set weight
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);

    // send dds msg
    arm_sdk_publisher->Write(msg);

    // sleep
    std::this_thread::sleep_for(sleep_time);
  }

  // set weight to 0
  msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(0);
  // send dds msg
  arm_sdk_publisher->Write(msg);
  
  std::cout << "Done!" << std::endl;

  return 0;
}
