/**
 * @file g1_fight_pose_example.cpp
 * @brief Automated fighting pose and punch demonstration for Unitree G1 humanoid robot
 * 
 * This program demonstrates a continuous cycling punch sequence using low-level motor control:
 * 1. Fight Guard Pose (defensive stance)
 * 2. Punch Ready Pose (preparing to strike)
 * 3. Punch Extended Pose (full extension)
 * 4. Return to Fight Guard
 * 5. Pause (brief hold before repeating)
 * 
 * The program uses direct motor control with PD gains and runs continuously
 * in a loop, creating a realistic fighting motion pattern.
 */

#include <yaml-cpp/yaml.h>       // For YAML configuration file parsing

#include <cmath>                  // For mathematical functions (clamp, fmod)
#include <memory>                 // For smart pointers (shared_ptr)
#include <mutex>                  // For thread synchronization
#include <shared_mutex>           // For read-write locks on shared data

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

/**
 * @class DataBuffer
 * @brief Thread-safe data buffer for sharing robot state between threads
 * 
 * Uses shared_mutex to allow multiple readers or single writer access.
 * This is used to safely pass motor state and IMU data from the subscriber
 * callback thread to the control thread.
 * 
 * @tparam T The type of data to store (MotorState, ImuState, etc.)
 */
template <typename T>
class DataBuffer {
 public:
  /**
   * @brief Store new data with write lock (exclusive access)
   * @param newData The data to store in the buffer
   */
  void SetData(const T &newData) {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = std::make_shared<T>(newData);
  }

  /**
   * @brief Retrieve data with read lock (shared access)
   * @return Shared pointer to const data, or nullptr if no data available
   */
  std::shared_ptr<const T> GetData() {
    std::shared_lock<std::shared_mutex> lock(mutex);
    return data ? data : nullptr;
  }

  /**
   * @brief Clear the buffer (reset to nullptr)
   */
  void Clear() {
    std::unique_lock<std::shared_mutex> lock(mutex);
    data = nullptr;
  }

 private:
  std::shared_ptr<T> data;    ///< Shared pointer to stored data
  std::shared_mutex mutex;    ///< Read-write lock for thread safety
};

/**
 * @struct ImuState
 * @brief Container for IMU (Inertial Measurement Unit) sensor data
 */
struct ImuState {
  std::array<float, 3> rpy = {};    ///< Roll, pitch, yaw orientation angles (radians)
  std::array<float, 3> omega = {};  ///< Angular velocities in x, y, z axes (rad/s)
};

/**
 * @struct MotorCommand
 * @brief PD control command for all 29 motors on the G1 robot
 * 
 * Each motor is controlled using a PD (Proportional-Derivative) controller:
 * torque = kp * (q_target - q_actual) + kd * (dq_target - dq_actual) + tau_ff
 */
struct MotorCommand {
  std::array<float, G1_NUM_MOTOR> q_target = {};   ///< Target joint positions (radians)
  std::array<float, G1_NUM_MOTOR> dq_target = {};  ///< Target joint velocities (rad/s)
  std::array<float, G1_NUM_MOTOR> kp = {};         ///< Proportional gains (position error feedback)
  std::array<float, G1_NUM_MOTOR> kd = {};         ///< Derivative gains (velocity damping)
  std::array<float, G1_NUM_MOTOR> tau_ff = {};     ///< Feedforward torque (Nm)
};

/**
 * @struct MotorState
 * @brief Current state feedback from all 29 motors
 */
struct MotorState {
  std::array<float, G1_NUM_MOTOR> q = {};   ///< Measured joint positions (radians)
  std::array<float, G1_NUM_MOTOR> dq = {};  ///< Measured joint velocities (rad/s)
};

/**
 * @enum MotorType
 * @brief Motor gearbox types with different torque/speed characteristics
 * 
 * Different joints use different motor types based on their load requirements:
 * - GearboxS (Small): Lower torque, used for wrists and waist
 * - GearboxM (Medium): Medium torque, used for shoulders and hips
 * - GearboxL (Large): High torque, used for knees
 */
enum MotorType { GearboxS = 0, GearboxM = 1, GearboxL = 2 };

/**
 * @brief Motor type assignment for all 29 joints on the G1 robot
 * 
 * Organized by body section:
 * - Legs (0-11): 12 motors with mix of M/L/S types for hip/knee/ankle
 * - Waist (12-14): 3 motors with M/S types for yaw/roll/pitch
 * - Arms (15-28): 14 motors all using S type for dexterity
 */
std::array<MotorType, G1_NUM_MOTOR> G1MotorType{
    // clang-format off
    // Left leg: hip(pitch,roll,yaw), knee, ankle(pitch,roll)
    GearboxM, GearboxM, GearboxM, GearboxL, GearboxS, GearboxS,
    // Right leg: hip(pitch,roll,yaw), knee, ankle(pitch,roll)
    GearboxM, GearboxM, GearboxM, GearboxL, GearboxS, GearboxS,
    // Waist: yaw, roll, pitch
    GearboxM, GearboxS, GearboxS,
    // Left arm: shoulder(pitch,roll,yaw), elbow, wrist(roll,pitch,yaw)
    GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS,
    // Right arm: shoulder(pitch,roll,yaw), elbow, wrist(roll,pitch,yaw)
    GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS, GearboxS
    // clang-format on
};

/**
 * @enum PRorAB
 * @brief Control mode selection for the robot
 * 
 * - PR (Position/Rotation): Standard position control mode
 * - AB (Advanced/Balance): Advanced balance control mode
 */
enum PRorAB { PR = 0, AB = 1 };

/**
 * @enum G1JointValidIndex
 * @brief Enumeration of arm joint indices (subset of all 29 motors)
 * 
 * These are the indices used for arm control in this program.
 * Full robot has indices 0-28 covering legs, waist, and arms.
 * This enum focuses only on the arm joints (15-28).
 */
enum G1JointValidIndex {
  LeftShoulderPitch = 15,   ///< Left shoulder pitch (arm up/down)
  LeftShoulderRoll = 16,    ///< Left shoulder roll (arm in/out)
  LeftShoulderYaw = 17,     ///< Left shoulder yaw (arm rotation)
  LeftElbow = 18,           ///< Left elbow pitch (bend)
  LeftWristRoll = 19,       ///< Left wrist roll (twist)
  LeftWristPitch = 20,      ///< Left wrist pitch
  LeftWristYaw = 21,        ///< Left wrist yaw
  RightShoulderPitch = 22,  ///< Right shoulder pitch (arm up/down)
  RightShoulderRoll = 23,   ///< Right shoulder roll (arm in/out)
  RightShoulderYaw = 24,    ///< Right shoulder yaw (arm rotation)
  RightElbow = 25,          ///< Right elbow pitch (bend)
  RightWristRoll = 26,      ///< Right wrist roll (twist)
  RightWristPitch = 27,     ///< Right wrist pitch
  RightWristYaw = 28        ///< Right wrist yaw
};

/**
 * @struct FightPose
 * @brief Fight Guard Pose - defensive fighting stance
 * 
 * Joint angles in radians for a defensive fighting stance:
 * - Left arm: Raised guard position protecting the face
 * - Right arm: Guard position near body, ready to strike
 * 
 * This is the starting and ending pose of the punch sequence.
 * All angles specified as constexpr for compile-time initialization.
 */
struct FightPose {
  // Left arm - defensive guard position
  static constexpr double left_shoulder_pitch = -0.9;   // Raise arm up
  static constexpr double left_shoulder_roll = 0.2;     // Slight outward
  static constexpr double left_shoulder_yaw = -0.1;      // Neutral
  static constexpr double left_elbow = -0.4;             // Bend elbow significantly
  static constexpr double left_wrist_roll = -0.5;        // Neutral
  static constexpr double left_wrist_pitch = 0.0;       // Neutral
  static constexpr double left_wrist_yaw = 0.0;         // Neutral
  
  // Right arm - ready to punch position
  static constexpr double right_shoulder_pitch = -0.7;  // Slightly raised
  static constexpr double right_shoulder_roll = -0.2;   // Slight inward
  static constexpr double right_shoulder_yaw = 0.0;     // Neutral
  static constexpr double right_elbow = -0.2;            // Bent ready to extend
  static constexpr double right_wrist_roll = 0.5;       // Neutral
  static constexpr double right_wrist_pitch = 0.0;      // Neutral
  static constexpr double right_wrist_yaw = 0.0;        // Neutral
};

// pose_name: "punch_ready"

// # Transition time when switching poses (seconds)
// transition_time: 3.0

// # Current pose joint angles (radians)
// current_pose:
//   left_arm:
//     shoulder_pitch: -0.9  # Negative = raise arm up
//     shoulder_roll: 0.2    # Positive = move arm outward
//     shoulder_yaw: -0.1     # Rotation
//     elbow: -0.4            # Positive = bend elbow
//     wrist_roll: -0.5       # Wrist rotation
//     wrist_pitch: 0.0      # Wrist pitch
//     wrist_yaw: 0.0        # Wrist yaw
//   right_arm:
//     shoulder_pitch: 0.3
//     shoulder_roll: -0.7    # Negative = move arm inward
//     shoulder_yaw: 0.0
//     elbow: -0.2
//     wrist_roll: 0.5
//     wrist_pitch: 0.0
//     wrist_yaw: 0.0

/**
 * @struct PunchReadyPose
 * @brief Punch Ready Pose - chambered position preparing for strike
 * 
 * Joint angles in radians preparing for the strike:
 * - Left arm: Maintains guard position (minimal change from FightPose)
 * - Right arm: Pulled back and chambered, ready to extend
 * 
 * This is the wind-up position before the punch is thrown.
 */
struct PunchReadyPose {
  // Left arm - defensive guard position
  static constexpr double left_shoulder_pitch = -0.9;
  static constexpr double left_shoulder_roll = 0.2;
  static constexpr double left_shoulder_yaw = -0.1;
  static constexpr double left_elbow = -0.4;
  static constexpr double left_wrist_roll = -0.5;
  static constexpr double left_wrist_pitch = 0.0;
  static constexpr double left_wrist_yaw = 0.0;
  
  // Right arm - ready to punch position
  static constexpr double right_shoulder_pitch = 0.3;
  static constexpr double right_shoulder_roll = -0.7;
  static constexpr double right_shoulder_yaw = 0.0;
  static constexpr double right_elbow = -0.2;
  static constexpr double right_wrist_roll = 0.5;
  static constexpr double right_wrist_pitch = 0.0;
  static constexpr double right_wrist_yaw = 0.0;
};

/**
 * @struct PunchPose
 * @brief Punch Extended Pose - full extension at strike point
 * 
 * Joint angles in radians at maximum punch extension:
 * - Left arm: Still maintaining guard position (copied from FightPose)
 * - Right arm: Fully extended forward with elbow nearly straight
 * 
 * This represents the end point of the striking motion.
 */
struct PunchPose {
  // Left arm stays in guard position
  static constexpr double left_shoulder_pitch = FightPose::left_shoulder_pitch;
  static constexpr double left_shoulder_roll = FightPose::left_shoulder_roll;
  static constexpr double left_shoulder_yaw = FightPose::left_shoulder_yaw;
  static constexpr double left_elbow = FightPose::left_elbow;
  static constexpr double left_wrist_roll = FightPose::left_wrist_roll;
  static constexpr double left_wrist_pitch = FightPose::left_wrist_pitch;
  static constexpr double left_wrist_yaw = FightPose::left_wrist_yaw;
  
  // Right arm - extended punch
  static constexpr double right_shoulder_pitch = -1.3;  // Slightly more forward
  static constexpr double right_shoulder_roll = -0.3;   // Less inward
  static constexpr double right_shoulder_yaw = 0.0;     // Slight rotation for punch
  static constexpr double right_elbow = 0.9;            // Mostly extended
  static constexpr double right_wrist_roll = -0.9;       // Neutral
  static constexpr double right_wrist_pitch = 0.0;      // Neutral
  static constexpr double right_wrist_yaw = 0.0;        // Neutral
};

/**
 * @brief Calculate CRC32 checksum for data integrity verification
 * 
 * Used to verify that received LowState messages haven't been corrupted
 * during transmission. The robot firmware includes a CRC field in each message.
 * 
 * @param ptr Pointer to data array (cast as uint32_t*)
 * @param len Length of data in uint32_t words
 * @return Calculated CRC32 checksum value
 */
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

/**
 * @brief Get appropriate proportional gain (Kp) based on motor type
 * 
 * Different motor types require different control gains due to their
 * varying torque and inertia characteristics.
 * 
 * @param type The motor gearbox type (S, M, or L)
 * @return Proportional gain value for position control
 */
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

/**
 * @brief Get appropriate derivative gain (Kd) based on motor type
 * 
 * Provides velocity damping to prevent oscillations and overshoot.
 * Currently uses uniform damping across all motor types.
 * 
 * @param type The motor gearbox type (S, M, or L)
 * @return Derivative gain value for velocity damping
 */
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
 * @class G1FightExample
 * @brief Main controller class for automated fighting pose demonstration
 * 
 * This class manages:
 * - DDS communication (publishing commands, subscribing to state)
 * - Motion state machine cycling through fight poses
 * - Smooth interpolation between poses
 * - Thread-safe data buffers for motor and IMU state
 * - Control loop running at 500Hz (2ms period)
 */
class G1FightExample {
 private:
  double time_;
  double control_dt_;           // [2ms]
  double stage1_duration_;      // [0.67 s] - move to fight pose
  double stage2_duration_;      // [0.67 s] - move to punch ready
  double stage3_duration_;      // [0.67 s] - throw punch
  double stage4_duration_;      // [0.67 s] - return to fight pose
  double pause_duration_;       // [0.33 s] - pause between cycles
  PRorAB mode_;
  uint8_t mode_machine_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_;

  std::shared_ptr<MotionSwitcherClient> msc;

 public:
  G1FightExample(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        stage1_duration_(0.67),       // Fight pose
        stage2_duration_(0.4),        // Punch ready (half speed: 0.2 -> 0.4)
        stage3_duration_(0.3),        // Punch extended (half speed: 0.15 -> 0.3)
        stage4_duration_(0.5),        // Return to fight pose (half speed: 0.25 -> 0.5)
        pause_duration_(0.33),        // Pause
        mode_(PR),
        mode_machine_(0) {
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

    // create publisher
    lowcmd_publisher_.reset(
        new ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(HG_CMD_TOPIC));
    lowcmd_publisher_->InitChannel();

    // create subscriber
    lowstate_subscriber_.reset(
        new ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(
            HG_STATE_TOPIC));
    lowstate_subscriber_->InitChannel(
        std::bind(&G1FightExample::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1FightExample::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1FightExample::Control, this);
        
    std::cout << "G1 Fight Pose Example initialized!" << std::endl;
    std::cout << "Sequence: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard -> Pause (repeats)" << std::endl;
  }

  /**
   * @brief Report current IMU orientation (roll, pitch, yaw) to console
   * 
   * Useful for debugging and monitoring robot's orientation during motion.
   */
  void ReportRPY() {
    const std::shared_ptr<const ImuState> imu_tmp_ptr =
        imu_state_buffer_.GetData();
    if (imu_tmp_ptr) {
      std::cout << "rpy: [" << imu_tmp_ptr->rpy.at(0) << ", "
                << imu_tmp_ptr->rpy.at(1) << ", " << imu_tmp_ptr->rpy.at(2)
                << "]" << std::endl;
    }
  }

  /**
   * @brief Callback function for receiving robot state messages
   * 
   * This function is called automatically when new state data arrives via DDS.
   * It:
   * 1. Verifies message integrity using CRC32 checksum
   * 2. Extracts motor positions and velocities for all 29 joints
   * 3. Extracts IMU data (orientation and angular velocity)
   * 4. Stores data in thread-safe buffers for use by control thread
   * 
   * @param message Pointer to incoming LowState_ message
   */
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

  /**
   * @brief Publish motor commands to the robot at 500Hz
   * 
   * This function runs in a separate thread and continuously sends
   * motor commands to the robot. It retrieves the latest command from
   * the command buffer, packages it into a DDS message, calculates CRC,
   * and publishes it.
   * 
   * Control loop frequency: 500Hz (2ms period)
   */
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
   * Used to create smooth transitions between poses by gradually
   * changing joint angles over time.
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
   * @brief Set target positions for all 14 arm joints
   * 
   * Helper function to update motor command with arm joint targets.
   * Takes individual joint angles and assigns them to the appropriate
   * indices in the motor command array.
   * 
   * @param cmd Motor command structure to update
   * @param left_shoulder_pitch Left shoulder pitch angle (radians)
   * @param left_shoulder_roll Left shoulder roll angle (radians)
   * @param left_shoulder_yaw Left shoulder yaw angle (radians)
   * @param left_elbow Left elbow angle (radians)
   * @param left_wrist_roll Left wrist roll angle (radians)
   * @param left_wrist_pitch Left wrist pitch angle (radians)
   * @param left_wrist_yaw Left wrist yaw angle (radians)
   * @param right_shoulder_pitch Right shoulder pitch angle (radians)
   * @param right_shoulder_roll Right shoulder roll angle (radians)
   * @param right_shoulder_yaw Right shoulder yaw angle (radians)
   * @param right_elbow Right elbow angle (radians)
   * @param right_wrist_roll Right wrist roll angle (radians)
   * @param right_wrist_pitch Right wrist pitch angle (radians)
   * @param right_wrist_yaw Right wrist yaw angle (radians)
   */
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

  /**
   * @brief Main control loop - executes fight sequence state machine
   * 
   * This function runs at 500Hz (2ms period) and implements a cyclic
   * state machine with 5 stages:
   * 
   * Stage 1: Move to fight guard pose (0.67s)
   * Stage 2: Move to punch ready pose (0.4s)
   * Stage 3: Throw punch (extend arm) (0.3s)
   * Stage 4: Return to fight guard pose (0.5s)
   * Stage 5: Pause in guard pose (0.33s)
   * 
   * Uses linear interpolation to smoothly transition between poses.
   * Non-arm joints (legs, waist) are kept at current position for stability.
   * 
   * Total cycle time: ~2.2 seconds, repeats indefinitely
   */
  void Control() {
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
        
        // Set all joints to current position (hold position) - keeps legs limp
        motor_command_tmp.q_target.at(i) = ms->q.at(i);
      }
      
      // Direct cycling phases: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard -> Pause
      double total_cycle_time = stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + pause_duration_;
      double cycle_time = fmod(time_, total_cycle_time);
      
      if (cycle_time < stage1_duration_) {
        // [Stage 1]: Move to fight guard pose (from current position)
        double ratio = std::clamp(cycle_time / stage1_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(ms->q.at(LeftShoulderPitch), FightPose::left_shoulder_pitch, ratio),
                     interpolate(ms->q.at(LeftShoulderRoll), FightPose::left_shoulder_roll, ratio),
                     interpolate(ms->q.at(LeftShoulderYaw), FightPose::left_shoulder_yaw, ratio),
                     interpolate(ms->q.at(LeftElbow), FightPose::left_elbow, ratio),
                     interpolate(ms->q.at(LeftWristRoll), FightPose::left_wrist_roll, ratio),
                     interpolate(ms->q.at(LeftWristPitch), FightPose::left_wrist_pitch, ratio),
                     interpolate(ms->q.at(LeftWristYaw), FightPose::left_wrist_yaw, ratio),
                     interpolate(ms->q.at(RightShoulderPitch), FightPose::right_shoulder_pitch, ratio),
                     interpolate(ms->q.at(RightShoulderRoll), FightPose::right_shoulder_roll, ratio),
                     interpolate(ms->q.at(RightShoulderYaw), FightPose::right_shoulder_yaw, ratio),
                     interpolate(ms->q.at(RightElbow), FightPose::right_elbow, ratio),
                     interpolate(ms->q.at(RightWristRoll), FightPose::right_wrist_roll, ratio),
                     interpolate(ms->q.at(RightWristPitch), FightPose::right_wrist_pitch, ratio),
                     interpolate(ms->q.at(RightWristYaw), FightPose::right_wrist_yaw, ratio));
        
        if (cycle_time < 0.1) {
          std::cout << "Stage 1: Moving to fight guard pose..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_) {
        // [Stage 2]: Move to punch ready pose
        double stage_time = cycle_time - stage1_duration_;
        double ratio = std::clamp(stage_time / stage2_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(FightPose::left_shoulder_pitch, PunchReadyPose::left_shoulder_pitch, ratio),
                     interpolate(FightPose::left_shoulder_roll, PunchReadyPose::left_shoulder_roll, ratio),
                     interpolate(FightPose::left_shoulder_yaw, PunchReadyPose::left_shoulder_yaw, ratio),
                     interpolate(FightPose::left_elbow, PunchReadyPose::left_elbow, ratio),
                     interpolate(FightPose::left_wrist_roll, PunchReadyPose::left_wrist_roll, ratio),
                     interpolate(FightPose::left_wrist_pitch, PunchReadyPose::left_wrist_pitch, ratio),
                     interpolate(FightPose::left_wrist_yaw, PunchReadyPose::left_wrist_yaw, ratio),
                     interpolate(FightPose::right_shoulder_pitch, PunchReadyPose::right_shoulder_pitch, ratio),
                     interpolate(FightPose::right_shoulder_roll, PunchReadyPose::right_shoulder_roll, ratio),
                     interpolate(FightPose::right_shoulder_yaw, PunchReadyPose::right_shoulder_yaw, ratio),
                     interpolate(FightPose::right_elbow, PunchReadyPose::right_elbow, ratio),
                     interpolate(FightPose::right_wrist_roll, PunchReadyPose::right_wrist_roll, ratio),
                     interpolate(FightPose::right_wrist_pitch, PunchReadyPose::right_wrist_pitch, ratio),
                     interpolate(FightPose::right_wrist_yaw, PunchReadyPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 2: Moving to punch ready pose..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_) {
        // [Stage 3]: Throw punch (punch extended)
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_;
        double ratio = std::clamp(stage_time / stage3_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(PunchReadyPose::left_shoulder_pitch, PunchPose::left_shoulder_pitch, ratio),
                     interpolate(PunchReadyPose::left_shoulder_roll, PunchPose::left_shoulder_roll, ratio),
                     interpolate(PunchReadyPose::left_shoulder_yaw, PunchPose::left_shoulder_yaw, ratio),
                     interpolate(PunchReadyPose::left_elbow, PunchPose::left_elbow, ratio),
                     interpolate(PunchReadyPose::left_wrist_roll, PunchPose::left_wrist_roll, ratio),
                     interpolate(PunchReadyPose::left_wrist_pitch, PunchPose::left_wrist_pitch, ratio),
                     interpolate(PunchReadyPose::left_wrist_yaw, PunchPose::left_wrist_yaw, ratio),
                     interpolate(PunchReadyPose::right_shoulder_pitch, PunchPose::right_shoulder_pitch, ratio),
                     interpolate(PunchReadyPose::right_shoulder_roll, PunchPose::right_shoulder_roll, ratio),
                     interpolate(PunchReadyPose::right_shoulder_yaw, PunchPose::right_shoulder_yaw, ratio),
                     interpolate(PunchReadyPose::right_elbow, PunchPose::right_elbow, ratio),
                     interpolate(PunchReadyPose::right_wrist_roll, PunchPose::right_wrist_roll, ratio),
                     interpolate(PunchReadyPose::right_wrist_pitch, PunchPose::right_wrist_pitch, ratio),
                     interpolate(PunchReadyPose::right_wrist_yaw, PunchPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 3: Throwing punch (extended)..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_) {
        // [Stage 4]: Return to fight guard pose
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_;
        double ratio = std::clamp(stage_time / stage4_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(PunchPose::left_shoulder_pitch, FightPose::left_shoulder_pitch, ratio),
                     interpolate(PunchPose::left_shoulder_roll, FightPose::left_shoulder_roll, ratio),
                     interpolate(PunchPose::left_shoulder_yaw, FightPose::left_shoulder_yaw, ratio),
                     interpolate(PunchPose::left_elbow, FightPose::left_elbow, ratio),
                     interpolate(PunchPose::left_wrist_roll, FightPose::left_wrist_roll, ratio),
                     interpolate(PunchPose::left_wrist_pitch, FightPose::left_wrist_pitch, ratio),
                     interpolate(PunchPose::left_wrist_yaw, FightPose::left_wrist_yaw, ratio),
                     interpolate(PunchPose::right_shoulder_pitch, FightPose::right_shoulder_pitch, ratio),
                     interpolate(PunchPose::right_shoulder_roll, FightPose::right_shoulder_roll, ratio),
                     interpolate(PunchPose::right_shoulder_yaw, FightPose::right_shoulder_yaw, ratio),
                     interpolate(PunchPose::right_elbow, FightPose::right_elbow, ratio),
                     interpolate(PunchPose::right_wrist_roll, FightPose::right_wrist_roll, ratio),
                     interpolate(PunchPose::right_wrist_pitch, FightPose::right_wrist_pitch, ratio),
                     interpolate(PunchPose::right_wrist_yaw, FightPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 4: Returning to fight guard pose..." << std::endl;
        }
        
      } else {
        // [Stage 5]: Pause in fight guard pose
        setArmTargets(motor_command_tmp,
                     FightPose::left_shoulder_pitch, FightPose::left_shoulder_roll, FightPose::left_shoulder_yaw,
                     FightPose::left_elbow, FightPose::left_wrist_roll, FightPose::left_wrist_pitch, FightPose::left_wrist_yaw,
                     FightPose::right_shoulder_pitch, FightPose::right_shoulder_roll, FightPose::right_shoulder_yaw,
                     FightPose::right_elbow, FightPose::right_wrist_roll, FightPose::right_wrist_pitch, FightPose::right_wrist_yaw);
        
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_;
        if (stage_time < 0.1) {
          std::cout << "Stage 5: Pause in fight guard pose... (cycle will restart)" << std::endl;
        }
      }

      motor_command_buffer_.SetData(motor_command_tmp);
    }
  }

  /**
   * @brief Map robot form and motion type to service name
   * 
   * Helper function to translate robot configuration codes into
   * human-readable service names.
   * 
   * @param form Robot form identifier ("0" for standard, others for wheeled)
   * @param name Motion service name ("normal", "ai", "advanced", etc.)
   * @return Human-readable service name string
   */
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

  /**
   * @brief Check if built-in motion control services are active
   * 
   * Queries the MotionSwitcherClient to determine if any motion control
   * services (sport_mode, ai_sport, etc.) are currently running.
   * These must be deactivated before low-level motor control can be used.
   * 
   * @return 1 if motion service is active, 0 if deactivated
   */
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
 * @brief Main function - initializes robot and runs fight pose sequence
 * 
 * Program flow:
 * 1. Parse command-line arguments (network interface required)
 * 2. Initialize DDS communication
 * 3. Create MotionSwitcherClient and deactivate built-in motion services
 * 4. Set up publisher for commands and subscriber for state feedback
 * 5. Create control threads (command writer at 500Hz, control loop at 500Hz)
 * 6. Run continuously until interrupted
 * 
 * @param argc Number of command-line arguments
 * @param argv Array of command-line arguments:
 *   - argv[1]: Network interface (required, e.g., "eth0", "enp0s1")
 * 
 * @return 0 on successful completion (never returns in normal operation)
 */
int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: g1_fight_pose_example network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1FightExample custom(networkInterface);

  while (true) sleep(10);

  return 0;
}

