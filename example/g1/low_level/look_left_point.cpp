#include <cmath>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <iostream>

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

enum G1JointIndex {
  WaistYaw = 12,
  WaistRoll = 13,
  WaistPitch = 14,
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

class G1LookLeftPointExample {
 private:
  double time_;
  double control_dt_;           // [2ms]
  double move_duration_;        // [1.5 s] - time to move waist
  double hold_duration_;        // [3.0 s] - time to hold position
  double return_duration_;      // [1.5 s] - time to return to original
  double total_duration_;       // total time for the complete movement
  PRorAB mode_;
  uint8_t mode_machine_;
  bool movement_complete_;
  double initial_waist_position_;
  double target_waist_position_;
  double initial_left_elbow_position_;
  double target_left_elbow_position_;
  
  // Right arm target positions
  struct RightArmPose {
    static constexpr double shoulder_pitch = -1.9;  // Negative = raise arm up
    static constexpr double shoulder_roll = -1.0;   // Negative for this arm
    static constexpr double shoulder_yaw = 0.0;     // Rotation
    static constexpr double elbow = 1.2;            // Positive = bend elbow
    static constexpr double wrist_roll = -1.1;       // Wrist rotation
    static constexpr double wrist_pitch = 0.0;      // Wrist pitch
    static constexpr double wrist_yaw = 0.0;        // Wrist yaw
  };
  
  double initial_right_shoulder_pitch_;
  double initial_right_shoulder_roll_;
  double initial_right_shoulder_yaw_;
  double initial_right_elbow_;
  double initial_right_wrist_roll_;
  double initial_right_wrist_pitch_;
  double initial_right_wrist_yaw_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_;

  std::shared_ptr<MotionSwitcherClient> msc;

 public:
  G1LookLeftPointExample(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        move_duration_(1.5),       // 1.5 seconds to move
        hold_duration_(3.0),       // 3 seconds to hold
        return_duration_(1.5),     // 1.5 seconds to return
        mode_(PR),
        mode_machine_(0),
        movement_complete_(false),
        initial_waist_position_(0.0),
        target_waist_position_(0.8),  // Move waist left
        initial_left_elbow_position_(0.0),
        target_left_elbow_position_(-0.4) {  // Raise left elbow
    
    total_duration_ = move_duration_ + hold_duration_ + return_duration_;
    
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
        std::bind(&G1LookLeftPointExample::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1LookLeftPointExample::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1LookLeftPointExample::Control, this);
        
    std::cout << "G1 Look Left Point Example initialized!" << std::endl;
    std::cout << "Sequence: Look left + raise left elbow + move right arm outward -> Hold for 3s -> Return to original -> Exit" << std::endl;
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

    // Store initial positions on first reading
    static bool first_reading = true;
    if (first_reading) {
      initial_waist_position_ = ms_tmp.q.at(WaistYaw);
      target_waist_position_ = initial_waist_position_ + target_waist_position_; 
      initial_left_elbow_position_ = ms_tmp.q.at(LeftElbow);

      // Capture initial right arm positions
      initial_right_shoulder_pitch_ = ms_tmp.q.at(RightShoulderPitch);
      initial_right_shoulder_roll_ = ms_tmp.q.at(RightShoulderRoll);
      initial_right_shoulder_yaw_ = ms_tmp.q.at(RightShoulderYaw);
      initial_right_elbow_ = ms_tmp.q.at(RightElbow);
      initial_right_wrist_roll_ = ms_tmp.q.at(RightWristRoll);
      initial_right_wrist_pitch_ = ms_tmp.q.at(RightWristPitch);
      initial_right_wrist_yaw_ = ms_tmp.q.at(RightWristYaw);

      first_reading = false;
      std::cout << "Initial waist position: " << initial_waist_position_ << " rad" << std::endl;
      std::cout << "Target waist position: " << target_waist_position_ << " rad" << std::endl;
      std::cout << "Initial left elbow position: " << initial_left_elbow_position_ << " rad" << std::endl;
      std::cout << "Target left elbow position: " << target_left_elbow_position_ << " rad" << std::endl;
      std::cout << "Initial right arm positions captured" << std::endl;
    }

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
    return start + (end - start) * std::clamp(ratio, 0.0, 1.0);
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
        
        // Set all joints to current position (hold position)
        motor_command_tmp.q_target.at(i) = ms->q.at(i);
      }
      
      // Check if movement is complete
      if (time_ >= total_duration_) {
        if (!movement_complete_) {
          std::cout << "Look left point movement complete! Exiting..." << std::endl;
          movement_complete_ = true;
          exit(0);
        }
        return;
      }
      
      // Control waist, left elbow, and right arm movement in phases
      if (time_ < move_duration_) {
        // Phase 1: Move waist left, left elbow up, and right arm to target pose
        double ratio = time_ / move_duration_;
        double waist_target = interpolate(initial_waist_position_, target_waist_position_, ratio);
        double left_elbow_target = interpolate(initial_left_elbow_position_, target_left_elbow_position_, ratio);
        
        // Right arm movement to target positions
        double right_shoulder_pitch_target = interpolate(initial_right_shoulder_pitch_, RightArmPose::shoulder_pitch, ratio);
        double right_shoulder_roll_target = interpolate(initial_right_shoulder_roll_, RightArmPose::shoulder_roll, ratio);
        double right_shoulder_yaw_target = interpolate(initial_right_shoulder_yaw_, RightArmPose::shoulder_yaw, ratio);
        double right_elbow_target = interpolate(initial_right_elbow_, RightArmPose::elbow, ratio);
        double right_wrist_roll_target = interpolate(initial_right_wrist_roll_, RightArmPose::wrist_roll, ratio);
        double right_wrist_pitch_target = interpolate(initial_right_wrist_pitch_, RightArmPose::wrist_pitch, ratio);
        double right_wrist_yaw_target = interpolate(initial_right_wrist_yaw_, RightArmPose::wrist_yaw, ratio);
        
        motor_command_tmp.q_target.at(WaistYaw) = waist_target;
        motor_command_tmp.q_target.at(LeftElbow) = left_elbow_target;
        
        // Set right arm targets
        motor_command_tmp.q_target.at(RightShoulderPitch) = right_shoulder_pitch_target;
        motor_command_tmp.q_target.at(RightShoulderRoll) = right_shoulder_roll_target;
        motor_command_tmp.q_target.at(RightShoulderYaw) = right_shoulder_yaw_target;
        motor_command_tmp.q_target.at(RightElbow) = right_elbow_target;
        motor_command_tmp.q_target.at(RightWristRoll) = right_wrist_roll_target;
        motor_command_tmp.q_target.at(RightWristPitch) = right_wrist_pitch_target;
        motor_command_tmp.q_target.at(RightWristYaw) = right_wrist_yaw_target;
        
        if (time_ < 0.1) {
          std::cout << "Phase 1: Moving waist left, raising left elbow, and positioning right arm..." << std::endl;
        }
      } else if (time_ < move_duration_ + hold_duration_) {
        // Phase 2: Hold at target positions for 3 seconds
        motor_command_tmp.q_target.at(WaistYaw) = target_waist_position_;
        motor_command_tmp.q_target.at(LeftElbow) = target_left_elbow_position_;
        
        // Hold right arm at target positions
        motor_command_tmp.q_target.at(RightShoulderPitch) = RightArmPose::shoulder_pitch;
        motor_command_tmp.q_target.at(RightShoulderRoll) = RightArmPose::shoulder_roll;
        motor_command_tmp.q_target.at(RightShoulderYaw) = RightArmPose::shoulder_yaw;
        motor_command_tmp.q_target.at(RightElbow) = RightArmPose::elbow;
        motor_command_tmp.q_target.at(RightWristRoll) = RightArmPose::wrist_roll;
        motor_command_tmp.q_target.at(RightWristPitch) = RightArmPose::wrist_pitch;
        motor_command_tmp.q_target.at(RightWristYaw) = RightArmPose::wrist_yaw;
        
        double phase_time = time_ - move_duration_;
        if (phase_time < 0.1) {
          std::cout << "Phase 2: Holding look left point position with right arm pose for 3 seconds..." << std::endl;
        }

      } else {
        // Phase 3: Return to original positions
        double phase_time = time_ - move_duration_ - hold_duration_;
        double ratio = phase_time / return_duration_;
        double waist_target = interpolate(target_waist_position_, initial_waist_position_, ratio);
        double left_elbow_target = interpolate(target_left_elbow_position_, initial_left_elbow_position_, ratio);

        // Return right arm to original positions
        double right_shoulder_pitch_target = interpolate(RightArmPose::shoulder_pitch, initial_right_shoulder_pitch_, ratio);
        double right_shoulder_roll_target = interpolate(RightArmPose::shoulder_roll, initial_right_shoulder_roll_, ratio);
        double right_shoulder_yaw_target = interpolate(RightArmPose::shoulder_yaw, initial_right_shoulder_yaw_, ratio);
        double right_elbow_target = interpolate(RightArmPose::elbow, initial_right_elbow_, ratio);
        double right_wrist_roll_target = interpolate(RightArmPose::wrist_roll, initial_right_wrist_roll_, ratio);
        double right_wrist_pitch_target = interpolate(RightArmPose::wrist_pitch, initial_right_wrist_pitch_, ratio);
        double right_wrist_yaw_target = interpolate(RightArmPose::wrist_yaw, initial_right_wrist_yaw_, ratio);

        motor_command_tmp.q_target.at(WaistYaw) = waist_target;
        motor_command_tmp.q_target.at(LeftElbow) = left_elbow_target;

        // Return right arm to original positions
        motor_command_tmp.q_target.at(RightShoulderPitch) = right_shoulder_pitch_target;
        motor_command_tmp.q_target.at(RightShoulderRoll) = right_shoulder_roll_target;
        motor_command_tmp.q_target.at(RightShoulderYaw) = right_shoulder_yaw_target;
        motor_command_tmp.q_target.at(RightElbow) = right_elbow_target;
        motor_command_tmp.q_target.at(RightWristRoll) = right_wrist_roll_target;
        motor_command_tmp.q_target.at(RightWristPitch) = right_wrist_pitch_target;
        motor_command_tmp.q_target.at(RightWristYaw) = right_wrist_yaw_target;
        

        if (phase_time < 0.1) {
          std::cout << "Phase 3: Returning to original position..." << std::endl;
        }
      }

      motor_command_buffer_.SetData(motor_command_tmp);
    }
  }

  std::string queryServiceName(std::string form, std::string name) {
      if(form == "0") {
          if(name == "normal" ) return "sport_mode"; 
          if(name == "ai" ) return "ai_sport"; 
          if(name == "advanced" ) return "advanced_sport"; 
      } else {
          if(name == "ai-w" ) return "wheeled_sport(go2W)"; 
          if(name == "normal-w" ) return "wheeled_sport(b2W)";
      }
      return "";
  }

  int queryMotionStatus() {
      std::string robotForm,motionName;
      int motionStatus;
      int32_t ret = msc->CheckMode(robotForm,motionName);
      if (ret == 0) {
          std::cout << "CheckMode succeeded." << std::endl;
      } else {
          std::cout << "CheckMode failed. Error code: " << ret << std::endl;
      }
      if(motionName.empty()) {
          std::cout << "The motion control-related service is deactivated." << std::endl;
          motionStatus = 0;
      } else {
          std::string serviceName = queryServiceName(robotForm,motionName);
          std::cout << "Service: "<<serviceName<< " is activate" << std::endl;
          motionStatus = 1;
      }
      return motionStatus;
  }
};

int main(int argc, char const *argv[]) {
  if (argc < 2) {
    std::cout << "Usage: look_left_point network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1LookLeftPointExample look_left_point_example(networkInterface);

  // Wait for the movement to complete (it will exit automatically)
  while (true) sleep(1);

  return 0;
}

