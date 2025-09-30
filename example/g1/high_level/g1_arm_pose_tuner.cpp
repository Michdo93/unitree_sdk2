#include <array>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>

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

class ArmPoseTuner {
public:
    std::array<float, 10> current_pose{};
    std::array<float, 10> target_pose{};
    
    unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> arm_sdk_publisher;
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> low_state_subscriber;
    unitree_hg::msg::dds_::LowState_ state_msg;
    unitree_hg::msg::dds_::LowCmd_ msg;
    
    float weight = 0.f;
    float kp = 60.f;
    float kd = 1.5f;
    float control_dt = 0.02f;
    bool running = false;
    
    ArmPoseTuner(const std::string& network_interface) {
        unitree::robot::ChannelFactory::Instance()->Init(0, network_interface.c_str());
        
        arm_sdk_publisher.reset(
            new unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(kTopicArmSDK));
        arm_sdk_publisher->InitChannel();
        
        low_state_subscriber.reset(
            new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(kTopicState));
        low_state_subscriber->InitChannel([&](const void *msg_ptr) {
            auto s = (const unitree_hg::msg::dds_::LowState_*)msg_ptr;
            memcpy(&state_msg, s, sizeof(unitree_hg::msg::dds_::LowState_));
        }, 1);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        readCurrentPose();
    }
    
    void readCurrentPose() {
        for (int i = 0; i < 10; ++i) {
            current_pose[i] = state_msg.motor_state().at(arm_joints[i]).q();
        }
    }
    
    void enable() {
        std::cout << "Enabling arm control..." << std::endl;
        float weight_rate = 0.2f;
        float delta_weight = weight_rate * control_dt;
        int steps = static_cast<int>(1.0f / delta_weight);
        
        for (int i = 0; i < steps; ++i) {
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
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        running = true;
        std::cout << "Arm control enabled (weight: " << weight << ")" << std::endl;
    }
    
    void disable() {
        std::cout << "Disabling arm control..." << std::endl;
        float weight_rate = 0.2f;
        float delta_weight = weight_rate * control_dt;
        
        while (weight > 0.01f) {
            weight -= delta_weight;
            weight = std::max(weight, 0.f);
            msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);
            arm_sdk_publisher->Write(msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(0);
        arm_sdk_publisher->Write(msg);
        running = false;
        std::cout << "Arm control disabled" << std::endl;
    }
    
    void moveToPose(const std::array<float, 10>& target, float duration = 2.0f) {
        if (!running) {
            std::cout << "Error: Arm control not enabled" << std::endl;
            return;
        }
        
        int steps = static_cast<int>(duration / control_dt);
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
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        current_pose = target;
    }
    
    void adjustJoint(int joint_idx, float delta) {
        if (!running || joint_idx < 0 || joint_idx >= 14) return;
        
        current_pose[joint_idx] += delta;
        
        msg.motor_cmd().at(arm_joints[joint_idx]).q(current_pose[joint_idx]);
        msg.motor_cmd().at(arm_joints[joint_idx]).dq(0);
        msg.motor_cmd().at(arm_joints[joint_idx]).kp(kp);
        msg.motor_cmd().at(arm_joints[joint_idx]).kd(kd);
        msg.motor_cmd().at(arm_joints[joint_idx]).tau(0);
        
        arm_sdk_publisher->Write(msg);
    }
    
    void printCurrentPose(const std::string& pose_name = "") {
        if (!pose_name.empty()) {
            std::cout << "\n// " << pose_name << std::endl;
        }
        std::cout << "Current pose values:" << std::endl;
        std::cout << std::fixed << std::setprecision(3);
        for (int i = 0; i < 10; ++i) {
            std::cout << "  " << std::setw(20) << std::left << joint_names[i] 
                      << " = " << std::setw(7) << std::right << current_pose[i] << "f;" << std::endl;
        }
        std::cout << std::endl;
    }
    
    void printAsStructArray(const std::string& struct_name) {
        std::cout << "\nstd::array<float, 10> " << struct_name << " = {" << std::endl;
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "    " << current_pose[0] << "f, " << current_pose[1] << "f, " 
                  << current_pose[2] << "f, " << current_pose[3] << "f, " << current_pose[4] << "f," << std::endl;
        std::cout << "    " << current_pose[5] << "f, " << current_pose[6] << "f, " 
                  << current_pose[7] << "f, " << current_pose[8] << "f, " << current_pose[9] << "f" << std::endl;
        std::cout << "};" << std::endl;
    }
};

void printHelp() {
    std::cout << "\n========== ARM POSE TUNER COMMANDS ==========" << std::endl;
    std::cout << "Navigation:" << std::endl;
    std::cout << "  0-13        - Select joint (0=L.Shoulder.Pitch ... 13=R.Wrist.Yaw)" << std::endl;
    std::cout << "  +/-         - Increase/decrease selected joint by 0.05 rad" << std::endl;
    std::cout << "  ++/--       - Increase/decrease selected joint by 0.01 rad" << std::endl;
    std::cout << "  +++/---     - Increase/decrease selected joint by 0.2 rad" << std::endl;
    std::cout << "\nPose Management:" << std::endl;
    std::cout << "  s <name>    - Save current pose (prints code to copy)" << std::endl;
    std::cout << "  zero        - Move all joints to zero position" << std::endl;
    std::cout << "  read        - Read and print current joint positions" << std::endl;
    std::cout << "\nOther:" << std::endl;
    std::cout << "  list        - List all joints with current values" << std::endl;
    std::cout << "  h/help      - Show this help" << std::endl;
    std::cout << "  q/quit      - Quit (disables arms safely)" << std::endl;
    std::cout << "============================================\n" << std::endl;
}

int main(int argc, char const *argv[]) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <network_interface>" << std::endl;
        std::cout << "Example: " << argv[0] << " eth0" << std::endl;
        exit(-1);
    }
    
    std::cout << "\n============================================" << std::endl;
    std::cout << "       G1 ARM POSE TUNER" << std::endl;
    std::cout << "============================================" << std::endl;
    std::cout << "Interactive tool to tune arm poses" << std::endl;
    std::cout << "Adjust joints incrementally and save values" << std::endl;
    std::cout << "============================================\n" << std::endl;
    
    ArmPoseTuner tuner(argv[1]);
    
    std::cout << "Initial joint positions:" << std::endl;
    tuner.printCurrentPose();
    
    std::cout << "Press ENTER to enable arm control..." << std::endl;
    std::cin.get();
    
    tuner.enable();
    
    printHelp();
    
    int selected_joint = 0;
    std::string line;
    
    std::cout << "\nSelected joint [" << selected_joint << "]: " << joint_names[selected_joint] << std::endl;
    std::cout << "> " << std::flush;
    
    while (std::getline(std::cin, line)) {
        // Trim whitespace
        line.erase(0, line.find_first_not_of(" \t"));
        line.erase(line.find_last_not_of(" \t") + 1);
        
        if (line.empty()) {
            std::cout << "> " << std::flush;
            continue;
        }
        
        // Parse command
        if (line == "q" || line == "quit") {
            break;
        } else if (line == "h" || line == "help") {
            printHelp();
        } else if (line == "list") {
            std::cout << "\nCurrent joint values:" << std::endl;
            for (int i = 0; i < 10; ++i) {
                std::cout << "  [" << i << "] " << std::setw(20) << std::left << joint_names[i] 
                          << " = " << std::fixed << std::setprecision(3) << tuner.current_pose[i] << " rad";
                if (i == selected_joint) std::cout << " <--";
                std::cout << std::endl;
            }
        } else if (line == "read") {
            tuner.readCurrentPose();
            tuner.printCurrentPose("Current Pose (read from robot)");
        } else if (line == "zero") {
            std::cout << "Moving to zero position..." << std::endl;
            std::array<float, 10> zero_pose{};
            tuner.moveToPose(zero_pose, 3.0f);
            std::cout << "Reached zero position" << std::endl;
        } else if (line.substr(0, 2) == "s ") {
            std::string pose_name = line.substr(2);
            tuner.printCurrentPose(pose_name);
            tuner.printAsStructArray(pose_name + "_target");
        } else if (line == "+") {
            tuner.adjustJoint(selected_joint, 0.05f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else if (line == "-") {
            tuner.adjustJoint(selected_joint, -0.05f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else if (line == "++") {
            tuner.adjustJoint(selected_joint, 0.01f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else if (line == "--") {
            tuner.adjustJoint(selected_joint, -0.01f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else if (line == "+++") {
            tuner.adjustJoint(selected_joint, 0.2f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else if (line == "---") {
            tuner.adjustJoint(selected_joint, -0.2f);
            std::cout << joint_names[selected_joint] << " = " << std::fixed << std::setprecision(3) 
                      << tuner.current_pose[selected_joint] << " rad" << std::endl;
        } else {
            // Try to parse as joint number
            try {
                int joint_num = std::stoi(line);
                if (joint_num >= 0 && joint_num < 10) {
                    selected_joint = joint_num;
                    std::cout << "Selected joint [" << selected_joint << "]: " << joint_names[selected_joint] 
                              << " (current: " << std::fixed << std::setprecision(3) 
                              << tuner.current_pose[selected_joint] << " rad)" << std::endl;
                } else {
                    std::cout << "Invalid joint number. Use 0-13." << std::endl;
                }
            } catch (...) {
                std::cout << "Unknown command. Type 'help' for commands." << std::endl;
            }
        }
        
        std::cout << "> " << std::flush;
    }
    
    tuner.disable();
    std::cout << "\nGoodbye!" << std::endl;
    
    return 0;
}
