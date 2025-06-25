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
  RightElbow = 25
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

class G1LookRightExample {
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
  double initial_right_elbow_position_;
  double target_right_elbow_position_;
  
  // Left arm target positions
  struct LeftArmPose {
    static constexpr double shoulder_pitch = -1.9;  // Negative = raise arm up
    static constexpr double shoulder_roll = 1.0;    // Positive = move arm outward
    static constexpr double shoulder_yaw = 0.0;     // Rotation
    static constexpr double elbow = 1.2;            // Positive = bend elbow
    static constexpr double wrist_roll = 1.1;       // Wrist rotation
    static constexpr double wrist_pitch = 0.0;      // Wrist pitch
    static constexpr double wrist_yaw = 0.0;        // Wrist yaw
  };
  
  // Initial left arm positions (to be captured at start)
  double initial_left_shoulder_pitch_;
  double initial_left_shoulder_roll_;
  double initial_left_shoulder_yaw_;
  double initial_left_elbow_;
  double initial_left_wrist_roll_;
  double initial_left_wrist_pitch_;
  double initial_left_wrist_yaw_;

  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
  DataBuffer<ImuState> imu_state_buffer_;

  ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;
  ThreadPtr command_writer_ptr_, control_thread_ptr_;

  std::shared_ptr<MotionSwitcherClient> msc;

 public:
  G1LookRightExample(std::string networkInterface)
      : time_(0.0),
        control_dt_(0.002),
        move_duration_(1.5),       // 1.5 seconds to move
        hold_duration_(3.0),       // 3 seconds to hold
        return_duration_(1.5),     // 1.5 seconds to return
        mode_(PR),
        mode_machine_(0),
        movement_complete_(false),
        initial_waist_position_(0.0),
        target_waist_position_(-0.8),  // Move waist right (positive)
        initial_right_elbow_position_(0.0),
        target_right_elbow_position_(-0.4) {  // Raise right elbow
    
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
        std::bind(&G1LookRightExample::LowStateHandler, this, std::placeholders::_1), 1);

    // create threads
    command_writer_ptr_ =
        CreateRecurrentThreadEx("command_writer", UT_CPU_ID_NONE, 2000,
                                &G1LookRightExample::LowCommandWriter, this);
    control_thread_ptr_ = CreateRecurrentThreadEx(
        "control", UT_CPU_ID_NONE, 2000, &G1LookRightExample::Control, this);
        
    std::cout << "G1 Look Right Example initialized!" << std::endl;
    std::cout << "Sequence: Look right + raise right elbow + move left arm -> Hold for 3s -> Return to original -> Exit" << std::endl;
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
      target_waist_position_ = initial_waist_position_ + target_waist_position_; // Add 0.6 radians (right)
      initial_right_elbow_position_ = ms_tmp.q.at(RightElbow);
      
      // Capture initial left arm positions
      initial_left_shoulder_pitch_ = ms_tmp.q.at(LeftShoulderPitch);
      initial_left_shoulder_roll_ = ms_tmp.q.at(LeftShoulderRoll);
      initial_left_shoulder_yaw_ = ms_tmp.q.at(LeftShoulderYaw);
      initial_left_elbow_ = ms_tmp.q.at(LeftElbow);
      initial_left_wrist_roll_ = ms_tmp.q.at(LeftWristRoll);
      initial_left_wrist_pitch_ = ms_tmp.q.at(LeftWristPitch);
      initial_left_wrist_yaw_ = ms_tmp.q.at(LeftWristYaw);
      
      first_reading = false;
      std::cout << "Initial waist position: " << initial_waist_position_ << " rad" << std::endl;
      std::cout << "Target waist position: " << target_waist_position_ << " rad" << std::endl;
      std::cout << "Initial right elbow position: " << initial_right_elbow_position_ << " rad" << std::endl;
      std::cout << "Target right elbow position: " << target_right_elbow_position_ << " rad" << std::endl;
      std::cout << "Initial left arm positions captured" << std::endl;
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
          std::cout << "Look right movement complete! Exiting..." << std::endl;
          movement_complete_ = true;
          exit(0);
        }
        return;
      }
      
      // Control waist, right elbow, and left arm movement in phases
      if (time_ < move_duration_) {
        // Phase 1: Move waist right, right elbow up, and left arm to target pose
        double ratio = time_ / move_duration_;
        double waist_target = interpolate(initial_waist_position_, target_waist_position_, ratio);
        double right_elbow_target = interpolate(initial_right_elbow_position_, target_right_elbow_position_, ratio);
        
        // Left arm movement to target positions
        double left_shoulder_pitch_target = interpolate(initial_left_shoulder_pitch_, LeftArmPose::shoulder_pitch, ratio);
        double left_shoulder_roll_target = interpolate(initial_left_shoulder_roll_, LeftArmPose::shoulder_roll, ratio);
        double left_shoulder_yaw_target = interpolate(initial_left_shoulder_yaw_, LeftArmPose::shoulder_yaw, ratio);
        double left_elbow_target = interpolate(initial_left_elbow_, LeftArmPose::elbow, ratio);
        double left_wrist_roll_target = interpolate(initial_left_wrist_roll_, LeftArmPose::wrist_roll, ratio);
        double left_wrist_pitch_target = interpolate(initial_left_wrist_pitch_, LeftArmPose::wrist_pitch, ratio);
        double left_wrist_yaw_target = interpolate(initial_left_wrist_yaw_, LeftArmPose::wrist_yaw, ratio);
        
        motor_command_tmp.q_target.at(WaistYaw) = waist_target;
        motor_command_tmp.q_target.at(RightElbow) = right_elbow_target;
        
        // Set left arm targets
        motor_command_tmp.q_target.at(LeftShoulderPitch) = left_shoulder_pitch_target;
        motor_command_tmp.q_target.at(LeftShoulderRoll) = left_shoulder_roll_target;
        motor_command_tmp.q_target.at(LeftShoulderYaw) = left_shoulder_yaw_target;
        motor_command_tmp.q_target.at(LeftElbow) = left_elbow_target;
        motor_command_tmp.q_target.at(LeftWristRoll) = left_wrist_roll_target;
        motor_command_tmp.q_target.at(LeftWristPitch) = left_wrist_pitch_target;
        motor_command_tmp.q_target.at(LeftWristYaw) = left_wrist_yaw_target;
        
        if (time_ < 0.1) {
          std::cout << "Phase 1: Moving waist right, raising right elbow, and positioning left arm..." << std::endl;
        }
        
      } else if (time_ < move_duration_ + hold_duration_) {
        // Phase 2: Hold at target positions for 3 seconds
        motor_command_tmp.q_target.at(WaistYaw) = target_waist_position_;
        motor_command_tmp.q_target.at(RightElbow) = target_right_elbow_position_;
        
        // Hold left arm at target positions
        motor_command_tmp.q_target.at(LeftShoulderPitch) = LeftArmPose::shoulder_pitch;
        motor_command_tmp.q_target.at(LeftShoulderRoll) = LeftArmPose::shoulder_roll;
        motor_command_tmp.q_target.at(LeftShoulderYaw) = LeftArmPose::shoulder_yaw;
        motor_command_tmp.q_target.at(LeftElbow) = LeftArmPose::elbow;
        motor_command_tmp.q_target.at(LeftWristRoll) = LeftArmPose::wrist_roll;
        motor_command_tmp.q_target.at(LeftWristPitch) = LeftArmPose::wrist_pitch;
        motor_command_tmp.q_target.at(LeftWristYaw) = LeftArmPose::wrist_yaw;
        
        double phase_time = time_ - move_duration_;
        if (phase_time < 0.1) {
          std::cout << "Phase 2: Holding look right position with left arm pose for 3 seconds..." << std::endl;
        }
        
      } else {
        // Phase 3: Return to original positions
        double phase_time = time_ - move_duration_ - hold_duration_;
        double ratio = phase_time / return_duration_;
        double waist_target = interpolate(target_waist_position_, initial_waist_position_, ratio);
        double right_elbow_target = interpolate(target_right_elbow_position_, initial_right_elbow_position_, ratio);
        
        // Return left arm to original positions
        double left_shoulder_pitch_target = interpolate(LeftArmPose::shoulder_pitch, initial_left_shoulder_pitch_, ratio);
        double left_shoulder_roll_target = interpolate(LeftArmPose::shoulder_roll, initial_left_shoulder_roll_, ratio);
        double left_shoulder_yaw_target = interpolate(LeftArmPose::shoulder_yaw, initial_left_shoulder_yaw_, ratio);
        double left_elbow_target = interpolate(LeftArmPose::elbow, initial_left_elbow_, ratio);
        double left_wrist_roll_target = interpolate(LeftArmPose::wrist_roll, initial_left_wrist_roll_, ratio);
        double left_wrist_pitch_target = interpolate(LeftArmPose::wrist_pitch, initial_left_wrist_pitch_, ratio);
        double left_wrist_yaw_target = interpolate(LeftArmPose::wrist_yaw, initial_left_wrist_yaw_, ratio);
        
        motor_command_tmp.q_target.at(WaistYaw) = waist_target;
        motor_command_tmp.q_target.at(RightElbow) = right_elbow_target;
        
        // Return left arm to original positions
        motor_command_tmp.q_target.at(LeftShoulderPitch) = left_shoulder_pitch_target;
        motor_command_tmp.q_target.at(LeftShoulderRoll) = left_shoulder_roll_target;
        motor_command_tmp.q_target.at(LeftShoulderYaw) = left_shoulder_yaw_target;
        motor_command_tmp.q_target.at(LeftElbow) = left_elbow_target;
        motor_command_tmp.q_target.at(LeftWristRoll) = left_wrist_roll_target;
        motor_command_tmp.q_target.at(LeftWristPitch) = left_wrist_pitch_target;
        motor_command_tmp.q_target.at(LeftWristYaw) = left_wrist_yaw_target;
        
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
    std::cout << "Usage: look_right network_interface_name"
              << std::endl;
    exit(0);
  }
  std::string networkInterface = argv[1];
  G1LookRightExample look_right_example(networkInterface);

  // Wait for the movement to complete (it will exit automatically)
  while (true) sleep(1);

  return 0;
}
