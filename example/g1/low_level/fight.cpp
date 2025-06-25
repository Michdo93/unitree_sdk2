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

// Fight pose joint angles (in radians)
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

// Punch ready pose (pre-punch position)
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

// Punch pose joint angles (extending right arm)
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

// Left punch ready pose (pre-punch position for left arm)
struct LeftPunchReadyPose {
  // Left arm - ready to punch position (inverted from right arm)
  static constexpr double left_shoulder_pitch = 0.3;
  static constexpr double left_shoulder_roll = 0.7;     // Positive (inverted from -0.7)
  static constexpr double left_shoulder_yaw = 0.0;
  static constexpr double left_elbow = -0.2;
  static constexpr double left_wrist_roll = -0.5;       // Negative (inverted from 0.5)
  static constexpr double left_wrist_pitch = 0.0;
  static constexpr double left_wrist_yaw = 0.0;
  
  // Right arm - defensive guard position
  static constexpr double right_shoulder_pitch = -0.9;
  static constexpr double right_shoulder_roll = -0.2;   // Negative (inverted from 0.2)
  static constexpr double right_shoulder_yaw = 0.1;     // Positive (inverted from -0.1)
  static constexpr double right_elbow = -0.4;
  static constexpr double right_wrist_roll = 0.5;       // Positive (inverted from -0.5)
  static constexpr double right_wrist_pitch = 0.0;
  static constexpr double right_wrist_yaw = 0.0;
};

// Left punch pose joint angles (extending left arm)
struct LeftPunchPose {
  // Left arm - extended punch
  static constexpr double left_shoulder_pitch = -1.3;  // Slightly more forward
  static constexpr double left_shoulder_roll = 0.3;    // Positive (inverted from -0.3)
  static constexpr double left_shoulder_yaw = 0.0;     // Slight rotation for punch
  static constexpr double left_elbow = 0.9;            // Mostly extended
  static constexpr double left_wrist_roll = 0.9;       // Positive (inverted from -0.9)
  static constexpr double left_wrist_pitch = 0.0;      // Neutral
  static constexpr double left_wrist_yaw = 0.0;        // Neutral
  
  // Right arm stays in guard position
  static constexpr double right_shoulder_pitch = FightPose::right_shoulder_pitch;
  static constexpr double right_shoulder_roll = FightPose::right_shoulder_roll;
  static constexpr double right_shoulder_yaw = FightPose::right_shoulder_yaw;
  static constexpr double right_elbow = FightPose::right_elbow;
  static constexpr double right_wrist_roll = FightPose::right_wrist_roll;
  static constexpr double right_wrist_pitch = FightPose::right_wrist_pitch;
  static constexpr double right_wrist_yaw = FightPose::right_wrist_yaw;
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

class G1FightExample {
 private:
  double time_;
  double control_dt_;           // [2ms]
  double stage1_duration_;      // [0.67 s] - move to fight pose
  double stage2_duration_;      // [0.67 s] - move to punch ready (right)
  double stage3_duration_;      // [0.67 s] - throw punch (right)
  double stage4_duration_;      // [0.67 s] - return to fight pose
  double stage5_duration_;      // [0.33 s] - pause between cycles
  double stage6_duration_;      // [0.67 s] - move to punch ready (left)
  double stage7_duration_;      // [0.67 s] - throw punch (left)
  double stage8_duration_;      // [0.67 s] - return to fight pose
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
        stage2_duration_(0.4),        // Right punch ready (half speed: 0.2 -> 0.4)
        stage3_duration_(0.3),        // Right punch extended (half speed: 0.15 -> 0.3)
        stage4_duration_(0.5),        // Return to fight pose (half speed: 0.25 -> 0.5)
        stage5_duration_(0.33),       // Pause
        stage6_duration_(0.4),        // Left punch ready (half speed: 0.2 -> 0.4)
        stage7_duration_(0.3),        // Left punch extended (half speed: 0.15 -> 0.3)
        stage8_duration_(0.5),        // Return to fight pose (half speed: 0.25 -> 0.5)
        pause_duration_(0.33),        // Final pause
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
    std::cout << "Sequence: Fight Guard -> Right Punch Ready -> Right Punch -> Fight Guard -> Pause -> Left Punch Ready -> Left Punch -> Fight Guard -> Pause (repeats)" << std::endl;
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
      
      // Direct cycling phases: Fight Guard -> Right Punch Ready -> Right Punch -> Fight Guard -> Pause -> Left Punch Ready -> Left Punch -> Fight Guard -> Pause
      double total_cycle_time = stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + stage5_duration_ + stage6_duration_ + stage7_duration_ + stage8_duration_ + pause_duration_;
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
          std::cout << "Stage 2: Moving to right punch ready pose..." << std::endl;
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
          std::cout << "Stage 3: Throwing right punch (extended)..." << std::endl;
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
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + stage5_duration_) {
        // [Stage 5]: Pause in fight guard pose
        setArmTargets(motor_command_tmp,
                     FightPose::left_shoulder_pitch, FightPose::left_shoulder_roll, FightPose::left_shoulder_yaw,
                     FightPose::left_elbow, FightPose::left_wrist_roll, FightPose::left_wrist_pitch, FightPose::left_wrist_yaw,
                     FightPose::right_shoulder_pitch, FightPose::right_shoulder_roll, FightPose::right_shoulder_yaw,
                     FightPose::right_elbow, FightPose::right_wrist_roll, FightPose::right_wrist_pitch, FightPose::right_wrist_yaw);
        
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_;
        if (stage_time < 0.1) {
          std::cout << "Stage 5: Pause in fight guard pose..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + stage5_duration_ + stage6_duration_) {
        // [Stage 6]: Move to left punch ready pose
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_ - stage5_duration_;
        double ratio = std::clamp(stage_time / stage6_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(FightPose::left_shoulder_pitch, LeftPunchReadyPose::left_shoulder_pitch, ratio),
                     interpolate(FightPose::left_shoulder_roll, LeftPunchReadyPose::left_shoulder_roll, ratio),
                     interpolate(FightPose::left_shoulder_yaw, LeftPunchReadyPose::left_shoulder_yaw, ratio),
                     interpolate(FightPose::left_elbow, LeftPunchReadyPose::left_elbow, ratio),
                     interpolate(FightPose::left_wrist_roll, LeftPunchReadyPose::left_wrist_roll, ratio),
                     interpolate(FightPose::left_wrist_pitch, LeftPunchReadyPose::left_wrist_pitch, ratio),
                     interpolate(FightPose::left_wrist_yaw, LeftPunchReadyPose::left_wrist_yaw, ratio),
                     interpolate(FightPose::right_shoulder_pitch, LeftPunchReadyPose::right_shoulder_pitch, ratio),
                     interpolate(FightPose::right_shoulder_roll, LeftPunchReadyPose::right_shoulder_roll, ratio),
                     interpolate(FightPose::right_shoulder_yaw, LeftPunchReadyPose::right_shoulder_yaw, ratio),
                     interpolate(FightPose::right_elbow, LeftPunchReadyPose::right_elbow, ratio),
                     interpolate(FightPose::right_wrist_roll, LeftPunchReadyPose::right_wrist_roll, ratio),
                     interpolate(FightPose::right_wrist_pitch, LeftPunchReadyPose::right_wrist_pitch, ratio),
                     interpolate(FightPose::right_wrist_yaw, LeftPunchReadyPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 6: Moving to left punch ready pose..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + stage5_duration_ + stage6_duration_ + stage7_duration_) {
        // [Stage 7]: Throw left punch (punch extended)
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_ - stage5_duration_ - stage6_duration_;
        double ratio = std::clamp(stage_time / stage7_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(LeftPunchReadyPose::left_shoulder_pitch, LeftPunchPose::left_shoulder_pitch, ratio),
                     interpolate(LeftPunchReadyPose::left_shoulder_roll, LeftPunchPose::left_shoulder_roll, ratio),
                     interpolate(LeftPunchReadyPose::left_shoulder_yaw, LeftPunchPose::left_shoulder_yaw, ratio),
                     interpolate(LeftPunchReadyPose::left_elbow, LeftPunchPose::left_elbow, ratio),
                     interpolate(LeftPunchReadyPose::left_wrist_roll, LeftPunchPose::left_wrist_roll, ratio),
                     interpolate(LeftPunchReadyPose::left_wrist_pitch, LeftPunchPose::left_wrist_pitch, ratio),
                     interpolate(LeftPunchReadyPose::left_wrist_yaw, LeftPunchPose::left_wrist_yaw, ratio),
                     interpolate(LeftPunchReadyPose::right_shoulder_pitch, LeftPunchPose::right_shoulder_pitch, ratio),
                     interpolate(LeftPunchReadyPose::right_shoulder_roll, LeftPunchPose::right_shoulder_roll, ratio),
                     interpolate(LeftPunchReadyPose::right_shoulder_yaw, LeftPunchPose::right_shoulder_yaw, ratio),
                     interpolate(LeftPunchReadyPose::right_elbow, LeftPunchPose::right_elbow, ratio),
                     interpolate(LeftPunchReadyPose::right_wrist_roll, LeftPunchPose::right_wrist_roll, ratio),
                     interpolate(LeftPunchReadyPose::right_wrist_pitch, LeftPunchPose::right_wrist_pitch, ratio),
                     interpolate(LeftPunchReadyPose::right_wrist_yaw, LeftPunchPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 7: Throwing left punch (extended)..." << std::endl;
        }
        
      } else if (cycle_time < stage1_duration_ + stage2_duration_ + stage3_duration_ + stage4_duration_ + stage5_duration_ + stage6_duration_ + stage7_duration_ + stage8_duration_) {
        // [Stage 8]: Return to fight guard pose
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_ - stage5_duration_ - stage6_duration_ - stage7_duration_;
        double ratio = std::clamp(stage_time / stage8_duration_, 0.0, 1.0);
        
        setArmTargets(motor_command_tmp,
                     interpolate(LeftPunchPose::left_shoulder_pitch, FightPose::left_shoulder_pitch, ratio),
                     interpolate(LeftPunchPose::left_shoulder_roll, FightPose::left_shoulder_roll, ratio),
                     interpolate(LeftPunchPose::left_shoulder_yaw, FightPose::left_shoulder_yaw, ratio),
                     interpolate(LeftPunchPose::left_elbow, FightPose::left_elbow, ratio),
                     interpolate(LeftPunchPose::left_wrist_roll, FightPose::left_wrist_roll, ratio),
                     interpolate(LeftPunchPose::left_wrist_pitch, FightPose::left_wrist_pitch, ratio),
                     interpolate(LeftPunchPose::left_wrist_yaw, FightPose::left_wrist_yaw, ratio),
                     interpolate(LeftPunchPose::right_shoulder_pitch, FightPose::right_shoulder_pitch, ratio),
                     interpolate(LeftPunchPose::right_shoulder_roll, FightPose::right_shoulder_roll, ratio),
                     interpolate(LeftPunchPose::right_shoulder_yaw, FightPose::right_shoulder_yaw, ratio),
                     interpolate(LeftPunchPose::right_elbow, FightPose::right_elbow, ratio),
                     interpolate(LeftPunchPose::right_wrist_roll, FightPose::right_wrist_roll, ratio),
                     interpolate(LeftPunchPose::right_wrist_pitch, FightPose::right_wrist_pitch, ratio),
                     interpolate(LeftPunchPose::right_wrist_yaw, FightPose::right_wrist_yaw, ratio));
        
        if (stage_time < 0.1) {
          std::cout << "Stage 8: Returning to fight guard pose..." << std::endl;
        }
        
      } else {
        // [Stage 9]: Final pause in fight guard pose
        setArmTargets(motor_command_tmp,
                     FightPose::left_shoulder_pitch, FightPose::left_shoulder_roll, FightPose::left_shoulder_yaw,
                     FightPose::left_elbow, FightPose::left_wrist_roll, FightPose::left_wrist_pitch, FightPose::left_wrist_yaw,
                     FightPose::right_shoulder_pitch, FightPose::right_shoulder_roll, FightPose::right_shoulder_yaw,
                     FightPose::right_elbow, FightPose::right_wrist_roll, FightPose::right_wrist_pitch, FightPose::right_wrist_yaw);
        
        double stage_time = cycle_time - stage1_duration_ - stage2_duration_ - stage3_duration_ - stage4_duration_ - stage5_duration_ - stage6_duration_ - stage7_duration_ - stage8_duration_;
        if (stage_time < 0.1) {
          std::cout << "Stage 9: Final pause in fight guard pose... (cycle will restart)" << std::endl;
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
    std::cout << "Usage: g1_fight_pose_example network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1FightExample custom(networkInterface);

  while (true) sleep(10);

  return 0;
}

