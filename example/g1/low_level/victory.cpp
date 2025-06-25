#include <yaml-cpp/yaml.h>

#include <cmath>
#include <memory>
#include <mutex>
#include <shared_mutex>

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

// Victory Pose 1 - Hands Up
struct VictoryPose1 {
  // Left arm - hands up victory position
  static constexpr double left_shoulder_pitch = -3.0;   // Raise arm up
  static constexpr double left_shoulder_roll = 1.6;     // Move arm outward
  static constexpr double left_shoulder_yaw = -1.5;     // Rotation
  static constexpr double left_elbow = 0.2;             // Bend elbow
  static constexpr double left_wrist_roll = 0.0;        // Wrist rotation
  static constexpr double left_wrist_pitch = 0.0;       // Wrist pitch
  static constexpr double left_wrist_yaw = 0.0;         // Wrist yaw
  
  // Right arm - hands up victory position
  static constexpr double right_shoulder_pitch = -3.0;
  static constexpr double right_shoulder_roll = -1.6;   // Move arm inward (negative)
  static constexpr double right_shoulder_yaw = 1.5;
  static constexpr double right_elbow = 0.2;
  static constexpr double right_wrist_roll = 0.0;
  static constexpr double right_wrist_pitch = 0.0;
  static constexpr double right_wrist_yaw = 0.0;
};

// Victory Pose 2 - Hands Up 2 (variation)
struct VictoryPose2 {
  // Left arm - hands up victory position variation
  static constexpr double left_shoulder_pitch = -3.0;   // Raise arm up
  static constexpr double left_shoulder_roll = 2.1;     // Move arm more outward
  static constexpr double left_shoulder_yaw = -1.5;     // Rotation
  static constexpr double left_elbow = -0.3;            // Different elbow position
  static constexpr double left_wrist_roll = 0.0;        // Wrist rotation
  static constexpr double left_wrist_pitch = 0.0;       // Wrist pitch
  static constexpr double left_wrist_yaw = 0.0;         // Wrist yaw
  
  // Right arm - hands up victory position variation
  static constexpr double right_shoulder_pitch = -3.0;
  static constexpr double right_shoulder_roll = -2.1;   // Move arm more inward (negative)
  static constexpr double right_shoulder_yaw = 1.5;
  static constexpr double right_elbow = -0.3;
  static constexpr double right_wrist_roll = 0.0;
  static constexpr double right_wrist_pitch = 0.0;
  static constexpr double right_wrist_yaw = 0.0;
};

// Zero Pose - All joints at zero (neutral position)
struct ZeroPose {
  // Left arm - all joints at zero
  static constexpr double left_shoulder_pitch = 0.0;
  static constexpr double left_shoulder_roll = 0.0;
  static constexpr double left_shoulder_yaw = 0.0;
  static constexpr double left_elbow = 0.0;
  static constexpr double left_wrist_roll = 0.0;
  static constexpr double left_wrist_pitch = 0.0;
  static constexpr double left_wrist_yaw = 0.0;
  
  // Right arm - all joints at zero
  static constexpr double right_shoulder_pitch = 0.0;
  static constexpr double right_shoulder_roll = 0.0;
  static constexpr double right_shoulder_yaw = 0.0;
  static constexpr double right_elbow = 0.0;
  static constexpr double right_wrist_roll = 0.0;
  static constexpr double right_wrist_pitch = 0.0;
  static constexpr double right_wrist_yaw = 0.0;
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

class G1VictoryExample {
 private:
  double time_;
  double control_dt_;           // [2ms]
  double initial_move_duration_; // [2.0 s] - initial move to victory pose 1 (longer)
  double loop_pose1_duration_;  // [0.3 s] - move to victory pose 1 in loops
  double loop_pose2_duration_;  // [0.3 s] - move to victory pose 2 in loops
  double exit_duration_;        // [2.0 s] - move to zero pose
  int max_cycles_;              // [5] - number of victory cycles
  int current_cycle_;
  bool sequence_complete_;
  bool initial_complete_;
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
  G1VictoryExample(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        initial_move_duration_(2.0),  // Initial move to victory pose 1 (longer)
        loop_pose1_duration_(0.3),    // Move to victory pose 1 in loops
        loop_pose2_duration_(0.3),    // Move to victory pose 2 in loops
        exit_duration_(2.0),          // Move to zero pose
        max_cycles_(5),               // Total number of cycles
        current_cycle_(0),
        sequence_complete_(false),
        initial_complete_(false),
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
        std::bind(&G1VictoryExample::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1VictoryExample::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1VictoryExample::Control, this);
        
    std::cout << "G1 Victory Example initialized!" << std::endl;
    std::cout << "Sequence: Victory Pose 1 -> Hold -> Victory Pose 2 -> Hold (5 cycles) -> Zero Pose -> Exit" << std::endl;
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
      
      // Check if sequence is complete
      if (sequence_complete_) {
        return;
      }
      
      // Phase 1: Initial move to Victory Pose 1 (longer duration)
      if (!initial_complete_) {
        if (time_ < initial_move_duration_) {
          // [Initial Phase]: Move to victory pose 1 (slow)
          double ratio = std::clamp(time_ / initial_move_duration_, 0.0, 1.0);
          
          setArmTargets(motor_command_tmp,
                       interpolate(ms->q.at(LeftShoulderPitch), VictoryPose1::left_shoulder_pitch, ratio),
                       interpolate(ms->q.at(LeftShoulderRoll), VictoryPose1::left_shoulder_roll, ratio),
                       interpolate(ms->q.at(LeftShoulderYaw), VictoryPose1::left_shoulder_yaw, ratio),
                       interpolate(ms->q.at(LeftElbow), VictoryPose1::left_elbow, ratio),
                       interpolate(ms->q.at(LeftWristRoll), VictoryPose1::left_wrist_roll, ratio),
                       interpolate(ms->q.at(LeftWristPitch), VictoryPose1::left_wrist_pitch, ratio),
                       interpolate(ms->q.at(LeftWristYaw), VictoryPose1::left_wrist_yaw, ratio),
                       interpolate(ms->q.at(RightShoulderPitch), VictoryPose1::right_shoulder_pitch, ratio),
                       interpolate(ms->q.at(RightShoulderRoll), VictoryPose1::right_shoulder_roll, ratio),
                       interpolate(ms->q.at(RightShoulderYaw), VictoryPose1::right_shoulder_yaw, ratio),
                       interpolate(ms->q.at(RightElbow), VictoryPose1::right_elbow, ratio),
                       interpolate(ms->q.at(RightWristRoll), VictoryPose1::right_wrist_roll, ratio),
                       interpolate(ms->q.at(RightWristPitch), VictoryPose1::right_wrist_pitch, ratio),
                       interpolate(ms->q.at(RightWristYaw), VictoryPose1::right_wrist_yaw, ratio));
          
          if (time_ < 0.1) {
            std::cout << "Initial Phase: Moving to Victory Pose 1 (slow movement)..." << std::endl;
          }
        } else {
          // Initial movement complete
          initial_complete_ = true;
          std::cout << "Initial movement complete! Starting fast victory loops..." << std::endl;
        }
      } else {
        // Phase 2: Fast loops between Victory Pose 1 and Victory Pose 2
        double loop_start_time = initial_move_duration_;
        double single_loop_time = loop_pose1_duration_ + loop_pose2_duration_;
        double total_loop_time = single_loop_time * max_cycles_;
        double loop_elapsed_time = time_ - loop_start_time;
        
        if (loop_elapsed_time < total_loop_time) {
          // Still in victory loops
          double loop_time = fmod(loop_elapsed_time, single_loop_time);
          int new_cycle = (int)(loop_elapsed_time / single_loop_time);
          
          // Check if we entered a new cycle
          if (new_cycle > current_cycle_) {
            current_cycle_ = new_cycle;
            std::cout << "Starting victory loop " << (current_cycle_ + 1) << "/" << max_cycles_ << std::endl;
          }
          
          if (loop_time < loop_pose1_duration_) {
            // [Loop Phase A]: Move to victory pose 1 (fast)
            double ratio = std::clamp(loop_time / loop_pose1_duration_, 0.0, 1.0);
            
            setArmTargets(motor_command_tmp,
                         interpolate(VictoryPose2::left_shoulder_pitch, VictoryPose1::left_shoulder_pitch, ratio),
                         interpolate(VictoryPose2::left_shoulder_roll, VictoryPose1::left_shoulder_roll, ratio),
                         interpolate(VictoryPose2::left_shoulder_yaw, VictoryPose1::left_shoulder_yaw, ratio),
                         interpolate(VictoryPose2::left_elbow, VictoryPose1::left_elbow, ratio),
                         interpolate(VictoryPose2::left_wrist_roll, VictoryPose1::left_wrist_roll, ratio),
                         interpolate(VictoryPose2::left_wrist_pitch, VictoryPose1::left_wrist_pitch, ratio),
                         interpolate(VictoryPose2::left_wrist_yaw, VictoryPose1::left_wrist_yaw, ratio),
                         interpolate(VictoryPose2::right_shoulder_pitch, VictoryPose1::right_shoulder_pitch, ratio),
                         interpolate(VictoryPose2::right_shoulder_roll, VictoryPose1::right_shoulder_roll, ratio),
                         interpolate(VictoryPose2::right_shoulder_yaw, VictoryPose1::right_shoulder_yaw, ratio),
                         interpolate(VictoryPose2::right_elbow, VictoryPose1::right_elbow, ratio),
                         interpolate(VictoryPose2::right_wrist_roll, VictoryPose1::right_wrist_roll, ratio),
                         interpolate(VictoryPose2::right_wrist_pitch, VictoryPose1::right_wrist_pitch, ratio),
                         interpolate(VictoryPose2::right_wrist_yaw, VictoryPose1::right_wrist_yaw, ratio));
            
          } else {
            // [Loop Phase B]: Move to victory pose 2 (fast)
            double stage_time = loop_time - loop_pose1_duration_;
            double ratio = std::clamp(stage_time / loop_pose2_duration_, 0.0, 1.0);
            
            setArmTargets(motor_command_tmp,
                         interpolate(VictoryPose1::left_shoulder_pitch, VictoryPose2::left_shoulder_pitch, ratio),
                         interpolate(VictoryPose1::left_shoulder_roll, VictoryPose2::left_shoulder_roll, ratio),
                         interpolate(VictoryPose1::left_shoulder_yaw, VictoryPose2::left_shoulder_yaw, ratio),
                         interpolate(VictoryPose1::left_elbow, VictoryPose2::left_elbow, ratio),
                         interpolate(VictoryPose1::left_wrist_roll, VictoryPose2::left_wrist_roll, ratio),
                         interpolate(VictoryPose1::left_wrist_pitch, VictoryPose2::left_wrist_pitch, ratio),
                         interpolate(VictoryPose1::left_wrist_yaw, VictoryPose2::left_wrist_yaw, ratio),
                         interpolate(VictoryPose1::right_shoulder_pitch, VictoryPose2::right_shoulder_pitch, ratio),
                         interpolate(VictoryPose1::right_shoulder_roll, VictoryPose2::right_shoulder_roll, ratio),
                         interpolate(VictoryPose1::right_shoulder_yaw, VictoryPose2::right_shoulder_yaw, ratio),
                         interpolate(VictoryPose1::right_elbow, VictoryPose2::right_elbow, ratio),
                         interpolate(VictoryPose1::right_wrist_roll, VictoryPose2::right_wrist_roll, ratio),
                         interpolate(VictoryPose1::right_wrist_pitch, VictoryPose2::right_wrist_pitch, ratio),
                         interpolate(VictoryPose1::right_wrist_yaw, VictoryPose2::right_wrist_yaw, ratio));
          }
          
        } else if (loop_elapsed_time < total_loop_time + exit_duration_) {
          // Phase 3: Exit sequence - move to zero pose
          if (!sequence_complete_) {
            std::cout << "All victory loops complete! Moving to zero pose..." << std::endl;
          }
          
          double exit_time = loop_elapsed_time - total_loop_time;
          double ratio = std::clamp(exit_time / exit_duration_, 0.0, 1.0);
          
          setArmTargets(motor_command_tmp,
                       interpolate(VictoryPose2::left_shoulder_pitch, ZeroPose::left_shoulder_pitch, ratio),
                       interpolate(VictoryPose2::left_shoulder_roll, ZeroPose::left_shoulder_roll, ratio),
                       interpolate(VictoryPose2::left_shoulder_yaw, ZeroPose::left_shoulder_yaw, ratio),
                       interpolate(VictoryPose2::left_elbow, ZeroPose::left_elbow, ratio),
                       interpolate(VictoryPose2::left_wrist_roll, ZeroPose::left_wrist_roll, ratio),
                       interpolate(VictoryPose2::left_wrist_pitch, ZeroPose::left_wrist_pitch, ratio),
                       interpolate(VictoryPose2::left_wrist_yaw, ZeroPose::left_wrist_yaw, ratio),
                       interpolate(VictoryPose2::right_shoulder_pitch, ZeroPose::right_shoulder_pitch, ratio),
                       interpolate(VictoryPose2::right_shoulder_roll, ZeroPose::right_shoulder_roll, ratio),
                       interpolate(VictoryPose2::right_shoulder_yaw, ZeroPose::right_shoulder_yaw, ratio),
                       interpolate(VictoryPose2::right_elbow, ZeroPose::right_elbow, ratio),
                       interpolate(VictoryPose2::right_wrist_roll, ZeroPose::right_wrist_roll, ratio),
                       interpolate(VictoryPose2::right_wrist_pitch, ZeroPose::right_wrist_pitch, ratio),
                       interpolate(VictoryPose2::right_wrist_yaw, ZeroPose::right_wrist_yaw, ratio));
          
        } else {
          // Final: Hold zero pose and exit
          if (!sequence_complete_) {
            std::cout << "Victory sequence complete! Arms at zero position. Exiting..." << std::endl;
            sequence_complete_ = true;
            
            // Final zero pose
            setArmTargets(motor_command_tmp,
                         ZeroPose::left_shoulder_pitch, ZeroPose::left_shoulder_roll, ZeroPose::left_shoulder_yaw,
                         ZeroPose::left_elbow, ZeroPose::left_wrist_roll, ZeroPose::left_wrist_pitch, ZeroPose::left_wrist_yaw,
                         ZeroPose::right_shoulder_pitch, ZeroPose::right_shoulder_roll, ZeroPose::right_shoulder_yaw,
                         ZeroPose::right_elbow, ZeroPose::right_wrist_roll, ZeroPose::right_wrist_pitch, ZeroPose::right_wrist_yaw);
            
            motor_command_buffer_.SetData(motor_command_tmp);
            
            // Exit after a brief delay
            sleep(1);
            exit(0);
          }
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
          std::cout << "Service: "<<serviceName<< " is activate" << std::endl;
          motionStatus = 1;
      }
      return motionStatus;
  }
};

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: victory network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1VictoryExample victory_example(networkInterface);

  while (true) sleep(10);

  return 0;
}
