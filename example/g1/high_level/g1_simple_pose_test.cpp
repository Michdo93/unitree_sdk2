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

enum JointIndex {
    kLeftHipPitch = 0, kLeftHipRoll = 1, kLeftHipYaw = 2,
    kLeftKnee = 3, kLeftAnkle = 4, kLeftAnkleRoll = 5,
    kRightHipPitch = 6, kRightHipRoll = 7, kRightHipYaw = 8,
    kRightKnee = 9, kRightAnkle = 10, kRightAnkleRoll = 11,
    kWaistYaw = 12, kWaistRoll = 13, kWaistPitch = 14,
    kLeftShoulderPitch = 15, kLeftShoulderRoll = 16, kLeftShoulderYaw = 17,
    kLeftElbowPitch = 18, kLeftElbowRoll = 19, kLeftWristPitch = 20, kLeftWristYaw = 21,
    kRightShoulderPitch = 22, kRightShoulderRoll = 23, kRightShoulderYaw = 24,
    kRightElbowPitch = 25, kRightElbowRoll = 26, kRightWristPitch = 27, kRightWristYaw = 28,
    kNotUsedJoint = 29
};

const char* joint_names[] = {
    "LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbowPitch", "LeftElbowRoll",
    "RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbowPitch", "RightElbowRoll"
};

std::array<JointIndex, 10> arm_joints = {
    JointIndex::kLeftShoulderPitch,  JointIndex::kLeftShoulderRoll,
    JointIndex::kLeftShoulderYaw,    JointIndex::kLeftElbowPitch,
    JointIndex::kLeftElbowRoll,
    JointIndex::kRightShoulderPitch, JointIndex::kRightShoulderRoll,
    JointIndex::kRightShoulderYaw,   JointIndex::kRightElbowPitch,
    JointIndex::kRightElbowRoll
};

// ===== EDIT YOUR POSES HERE =====
// Paste the output from g1_arm_pose_tuner here
// Note: Only 10 joints (removed wrist pitch/yaw)

// Pose 1: Fight Guard Pose
std::array<float, 10> pose1_target = {
    -0.922f, 0.235f, -0.102f, -0.504f, -0.357f,
    -0.568f, -0.150f, 0.109f, -0.550f, 0.008f
};

// Pose 2: Punch Ready Pose
std::array<float, 10> pose2_target = {
    -0.925f, 0.235f, -0.102f, -0.504f, -0.357f,
    1.101f, -0.334f, 0.018f, -0.722f, 0.815f
};

// Pose 3: Punch Extended Pose
std::array<float, 10> pose3_target = {
    -0.922f, 0.235f, -0.102f, -0.504f, -0.357f,
    -1.547f, -0.263f, 0.024f, 1.251f, -1.233f
};

// =================================

void print_pose_comparison(const std::string& label, 
                           const std::array<float, 10>& actual,
                           const std::array<float, 10>& target) {
    std::cout << "\n" << label << ":" << std::endl;
    std::cout << "Joint                | Target    | Actual    | Error     " << std::endl;
    std::cout << "---------------------+-----------+-----------+-----------" << std::endl;
    
    float max_error = 0.0f;
    int max_error_joint = 0;
    
    for (int i = 0; i < 10; ++i) {
        float error = std::abs(actual[i] - target[i]);
        if (error > max_error) {
            max_error = error;
            max_error_joint = i;
        }
        
        printf("%-20s | %9.4f | %9.4f | %9.4f %s\n",
               joint_names[i],
               target[i],
               actual[i],
               error,
               (error > 0.1f) ? "<!>" : "");
    }
    
    std::cout << "\nMax error: " << max_error << " rad (" 
              << (max_error * 180.0f / 3.14159f) << " deg) at " 
              << joint_names[max_error_joint] << std::endl;
}

int main(int argc, char const *argv[]) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <network_interface> [move_duration]" << std::endl;
        std::cout << "Example: " << argv[0] << " eth0 2.0" << std::endl;
        std::cout << "\nThis is a simplified test that moves through 3 poses." << std::endl;
        std::cout << "Edit the pose arrays in the source code to test your tuned poses." << std::endl;
        std::cout << "\nNote: Uses 10 joints (no wrist pitch/yaw)" << std::endl;
        exit(-1);
    }
    
    float move_duration = 2.0f;
    if (argc >= 3) {
        move_duration = std::stof(argv[2]);
    }
    
    std::cout << "\n=== Simple 3-Pose Test ===" << std::endl;
    std::cout << "Network: " << argv[1] << std::endl;
    std::cout << "Move duration: " << move_duration << " seconds" << std::endl;
    std::cout << "Joints: 10 (no wrist pitch/yaw)" << std::endl;
    std::cout << "\nSequence: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard" << std::endl;
    std::cout << "===========================\n" << std::endl;
    
    // Initialize communication
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    
    unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> arm_sdk_publisher;
    unitree_hg::msg::dds_::LowCmd_ msg;
    
    arm_sdk_publisher.reset(
        new unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(kTopicArmSDK));
    arm_sdk_publisher->InitChannel();
    
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> low_state_subscriber;
    unitree_hg::msg::dds_::LowState_ state_msg;
    
    low_state_subscriber.reset(
        new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(kTopicState));
    low_state_subscriber->InitChannel([&](const void *msg_ptr) {
        auto s = (const unitree_hg::msg::dds_::LowState_*)msg_ptr;
        memcpy(&state_msg, s, sizeof(unitree_hg::msg::dds_::LowState_));
    }, 1);
    
    // Control parameters
    float weight = 0.f;
    float weight_rate = 0.2f;
    float kp = 60.f;
    float kd = 1.5f;
    float control_dt = 0.02f;
    float delta_weight = weight_rate * control_dt;
    
    auto sleep_time = std::chrono::milliseconds(static_cast<int>(control_dt * 1000));
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Read initial position
    std::array<float, 10> current_pose;
    std::cout << "Reading initial joint positions..." << std::endl;
    for (int i = 0; i < 10; ++i) {
        current_pose[i] = state_msg.motor_state().at(arm_joints[i]).q();
        std::cout << "  " << joint_names[i] << ": " << current_pose[i] << std::endl;
    }
    
    std::cout << "\nPress ENTER to enable arm control..." << std::endl;
    std::cin.get();
    
    // Enable control
    std::cout << "Enabling arm control..." << std::endl;
    int enable_steps = static_cast<int>(1.0f / delta_weight);
    
    for (int i = 0; i < enable_steps; ++i) {
        weight = std::min(weight + delta_weight, 1.0f);
        msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
        
        for (int j = 0; j < 10; ++j) {
            msg.motor_cmd().at(arm_joints[j]).q(current_pose[j]);
            msg.motor_cmd().at(arm_joints[j]).dq(0);
            msg.motor_cmd().at(arm_joints[j]).kp(kp);
            msg.motor_cmd().at(arm_joints[j]).kd(kd);
            msg.motor_cmd().at(arm_joints[j]).tau(0);
        }
        
        arm_sdk_publisher->Write(msg);
        std::this_thread::sleep_for(sleep_time);
    }
    
    std::cout << "Arm control enabled (weight: " << weight << ")\n" << std::endl;
    
    // Function to move to a target pose
    auto move_to_pose = [&](const std::array<float, 10>& target, const std::string& pose_name) {
        std::cout << "Moving to " << pose_name << "..." << std::endl;
        
        int steps = static_cast<int>(move_duration / control_dt);
        std::array<float, 10> start_pose = current_pose;
        
        for (int step = 0; step <= steps; ++step) {
            float ratio = static_cast<float>(step) / steps;
            
            for (int j = 0; j < 10; ++j) {
                float pos = start_pose[j] + (target[j] - start_pose[j]) * ratio;
                msg.motor_cmd().at(arm_joints[j]).q(pos);
                msg.motor_cmd().at(arm_joints[j]).dq(0);
                msg.motor_cmd().at(arm_joints[j]).kp(kp);
                msg.motor_cmd().at(arm_joints[j]).kd(kd);
                msg.motor_cmd().at(arm_joints[j]).tau(0);
            }
            
            arm_sdk_publisher->Write(msg);
            std::this_thread::sleep_for(sleep_time);
        }
        
        current_pose = target;
        
        // Wait a bit and read actual position
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        std::array<float, 10> actual_pose;
        for (int i = 0; i < 10; ++i) {
            actual_pose[i] = state_msg.motor_state().at(arm_joints[i]).q();
        }
        
        print_pose_comparison(pose_name + " - Reached", actual_pose, target);
        
        std::cout << "\nHolding for 1 second..." << std::endl;
        for (int i = 0; i < 50; ++i) {
            arm_sdk_publisher->Write(msg);
            std::this_thread::sleep_for(sleep_time);
        }
    };
    
    // Execute sequence
    std::cout << "\n=== Starting 3-Pose Sequence ===" << std::endl;
    
    std::cout << "\nPress ENTER to move to Fight Guard Pose..." << std::endl;
    std::cin.get();
    move_to_pose(pose1_target, "Fight Guard Pose");
    
    std::cout << "\nPress ENTER to move to Punch Ready Pose..." << std::endl;
    std::cin.get();
    move_to_pose(pose2_target, "Punch Ready Pose");
    
    std::cout << "\nPress ENTER to move to Punch Extended Pose..." << std::endl;
    std::cin.get();
    move_to_pose(pose3_target, "Punch Extended Pose");
    
    std::cout << "\nPress ENTER to return to Fight Guard Pose..." << std::endl;
    std::cin.get();
    move_to_pose(pose1_target, "Fight Guard Pose (return)");
    
    // Disable control
    std::cout << "\nDisabling arm control..." << std::endl;
    while (weight > 0.01f) {
        weight -= delta_weight;
        weight = std::max(weight, 0.f);
        msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
        arm_sdk_publisher->Write(msg);
        std::this_thread::sleep_for(sleep_time);
    }
    
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(0);
    arm_sdk_publisher->Write(msg);
    
    std::cout << "\nDone!" << std::endl;
    
    return 0;
}
