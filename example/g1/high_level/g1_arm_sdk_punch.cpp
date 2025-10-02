/**
 * @file g1_arm_sdk_punch.cpp
 * @brief Automated punching motion demonstration for Unitree G1 humanoid robot
 * 
 * This program demonstrates a punch sequence using the arm SDK interface:
 * 1. Fight Guard Pose (defensive stance)
 * 2. Punch Ready Pose (preparing to strike)
 * 3. Punch Extended Pose (full extension)
 * 4. Return to Fight Guard
 * 
 * The program uses position control with configurable timing and can repeat
 * the sequence multiple times.
 */

#include <array>      // For std::array container
#include <chrono>     // For time-based operations
#include <iostream>   // For console I/O
#include <thread>     // For sleep operations
#include <cmath>      // For mathematical functions (abs)
#include <string>     // For string operations

// Unitree SDK headers for low-level robot control
#include <unitree/idl/hg/LowCmd_.hpp>                    // Low-level command messages
#include <unitree/idl/hg/LowState_.hpp>                  // Low-level state messages
#include <unitree/robot/channel/channel_publisher.hpp>   // DDS publisher interface
#include <unitree/robot/channel/channel_subscriber.hpp>  // DDS subscriber interface

// DDS topic names for robot communication
static const std::string kTopicArmSDK = "rt/arm_sdk";  ///< Topic for sending arm control commands
static const std::string kTopicState = "rt/lowstate";   ///< Topic for receiving robot state feedback

/**
 * @enum JointIndex
 * @brief Enumeration of all joint indices in the G1 humanoid robot
 * 
 * The G1 robot has 29 controllable joints organized as follows:
 * - Legs: 12 joints (6 per leg for hip, knee, ankle movements)
 * - Waist: 3 joints (yaw, roll, pitch for torso orientation)
 * - Arms: 14 joints (7 per arm for shoulder, elbow, wrist movements)
 * - Special: 1 control index (kNotUsedJoint used for weight parameter)
 */
enum JointIndex {
    // Left leg joints (6 DOF)
    kLeftHipPitch = 0,      ///< Left hip pitch (forward/backward)
    kLeftHipRoll = 1,       ///< Left hip roll (side-to-side)
    kLeftHipYaw = 2,        ///< Left hip yaw (rotation)
    kLeftKnee = 3,          ///< Left knee pitch
    kLeftAnkle = 4,         ///< Left ankle pitch
    kLeftAnkleRoll = 5,     ///< Left ankle roll
    
    // Right leg joints (6 DOF)
    kRightHipPitch = 6,     ///< Right hip pitch (forward/backward)
    kRightHipRoll = 7,      ///< Right hip roll (side-to-side)
    kRightHipYaw = 8,       ///< Right hip yaw (rotation)
    kRightKnee = 9,         ///< Right knee pitch
    kRightAnkle = 10,       ///< Right ankle pitch
    kRightAnkleRoll = 11,   ///< Right ankle roll
    
    // Waist/torso joints (3 DOF)
    kWaistYaw = 12,         ///< Waist rotation (left/right turn)
    kWaistRoll = 13,        ///< Waist lateral tilt (side bend)
    kWaistPitch = 14,       ///< Waist forward/backward tilt
    
    // Left arm joints (7 DOF)
    kLeftShoulderPitch = 15,  ///< Left shoulder pitch (arm up/down)
    kLeftShoulderRoll = 16,   ///< Left shoulder roll (arm in/out)
    kLeftShoulderYaw = 17,    ///< Left shoulder yaw (arm rotation)
    kLeftElbowPitch = 18,     ///< Left elbow bend
    kLeftElbowRoll = 19,      ///< Left elbow twist
    kLeftWristPitch = 20,     ///< Left wrist pitch
    kLeftWristYaw = 21,       ///< Left wrist yaw
    
    // Right arm joints (7 DOF)
    kRightShoulderPitch = 22, ///< Right shoulder pitch (arm up/down)
    kRightShoulderRoll = 23,  ///< Right shoulder roll (arm in/out)
    kRightShoulderYaw = 24,   ///< Right shoulder yaw (arm rotation)
    kRightElbowPitch = 25,    ///< Right elbow bend
    kRightElbowRoll = 26,     ///< Right elbow twist
    kRightWristPitch = 27,    ///< Right wrist pitch
    kRightWristYaw = 28,      ///< Right wrist yaw
    
    // Special control index
    kNotUsedJoint = 29        ///< Control weight parameter (0=disabled, 1=full control)
};

/**
 * @brief Human-readable names for the controlled arm and waist joints
 * 
 * This array provides display names for the 13 joints controlled by this program.
 * Order matches the arm_joints array for easy indexing.
 */
const char* joint_names[] = {
    "LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbowPitch", "LeftElbowRoll",
    "RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbowPitch", "RightElbowRoll",
    "WaistYaw", "WaistRoll", "WaistPitch"
};

/**
 * @brief Array of joint indices that are controlled during the punch sequence
 * 
 * This includes:
 * - Left arm: 5 joints (shoulder pitch/roll/yaw, elbow pitch/roll)
 * - Right arm: 5 joints (shoulder pitch/roll/yaw, elbow pitch/roll) - the punching arm
 * - Waist: 3 joints (yaw, roll, pitch) - kept at zero for stability
 * 
 * Total: 13 controlled joints
 * Note: Wrists and legs are not controlled in this example
 */
std::array<JointIndex, 13> arm_joints = {
    JointIndex::kLeftShoulderPitch,  JointIndex::kLeftShoulderRoll,
    JointIndex::kLeftShoulderYaw,    JointIndex::kLeftElbowPitch,
    JointIndex::kLeftElbowRoll,
    JointIndex::kRightShoulderPitch, JointIndex::kRightShoulderRoll,
    JointIndex::kRightShoulderYaw,   JointIndex::kRightElbowPitch,
    JointIndex::kRightElbowRoll,
    JointIndex::kWaistYaw,          JointIndex::kWaistRoll,
    JointIndex::kWaistPitch
};

/**
 * @brief Pose 1: Fight Guard Pose (Defensive Stance)
 * 
 * Joint angles in radians for a defensive fighting stance:
 * - Left arm: Raised guard position protecting the face
 * - Right arm: Guard position near body
 * - Waist: Centered and stable (all zeros)
 * 
 * This is the starting and ending pose of the punch sequence.
 */
std::array<float, 13> pose1_target = {
    // Left arm joints (5 values)
    -0.922f, 0.235f, -0.102f, -0.504f, -0.357f,  // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Right arm joints (5 values)
    -0.568f, -0.150f, 0.109f, -0.550f, 0.008f,   // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Waist joints (3 values) - locked at zero for stability
    0.0f, 0.0f, 0.0f  // Waist yaw, roll, pitch
};

/**
 * @brief Pose 2: Punch Ready Pose (Chambered Position)
 * 
 * Joint angles in radians preparing for the strike:
 * - Left arm: Maintains guard position (minimal change from pose1)
 * - Right arm: Pulled back and chambered, ready to extend
 * - Waist: Centered and stable (all zeros)
 * 
 * This is the wind-up position before the punch is thrown.
 */
std::array<float, 13> pose2_target = {
    // Left arm joints (5 values) - remains in guard
    -0.925f, 0.235f, -0.102f, -0.504f, -0.357f,  // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Right arm joints (5 values) - chambered for punch
    1.101f, -0.334f, 0.018f, -0.722f, 0.815f,    // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Waist joints (3 values) - locked at zero for stability
    0.0f, 0.0f, 0.0f  // Waist yaw, roll, pitch
};

/**
 * @brief Pose 3: Punch Extended Pose (Full Extension)
 * 
 * Joint angles in radians at maximum punch extension:
 * - Left arm: Still maintaining guard position
 * - Right arm: Fully extended forward with elbow nearly straight
 * - Waist: Centered and stable (all zeros)
 * 
 * This represents the end point of the striking motion.
 */
std::array<float, 13> pose3_target = {
    // Left arm joints (5 values) - maintains guard throughout
    -0.922f, 0.235f, -0.102f, -0.504f, -0.357f,  // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Right arm joints (5 values) - fully extended punch
    -1.547f, -0.263f, 0.024f, 1.251f, -1.233f,   // Shoulder pitch/roll/yaw, Elbow pitch/roll
    // Waist joints (3 values) - locked at zero for stability
    0.0f, 0.0f, 0.0f  // Waist yaw, roll, pitch
};

/**
 * @brief Prints a formatted comparison table between target and actual joint positions
 * 
 * This function displays:
 * - Joint-by-joint comparison of target vs actual angles
 * - Error magnitude for each joint (in radians)
 * - Warning indicator (<!>) for errors exceeding 0.1 radians
 * - Summary showing the joint with maximum error
 * 
 * @param label Descriptive label for this pose comparison
 * @param actual The measured joint angles from robot feedback (radians)
 * @param target The commanded target angles (radians)
 */
void print_pose_comparison(const std::string& label, 
                           const std::array<float, 13>& actual,
                           const std::array<float, 13>& target) {
    // Print table header
    std::cout << "\n" << label << ":" << std::endl;
    std::cout << "Joint                | Target    | Actual    | Error     " << std::endl;
    std::cout << "---------------------+-----------+-----------+-----------" << std::endl;
    
    // Track the maximum error for summary
    float max_error = 0.0f;
    int max_error_joint = 0;
    
    // Print each joint's comparison
    for (int i = 0; i < 13; ++i) {
        float error = std::abs(actual[i] - target[i]);
        
        // Update max error tracking
        if (error > max_error) {
            max_error = error;
            max_error_joint = i;
        }
        
        // Print row with warning indicator if error is large (>0.1 rad ≈ 5.7 deg)
        printf("%-20s | %9.4f | %9.4f | %9.4f %s\n",
               joint_names[i],
               target[i],
               actual[i],
               error,
               (error > 0.1f) ? "<!>" : "");  // Warning for significant errors
    }
    
    // Print summary: worst-case error in both radians and degrees
    std::cout << "\nMax error: " << max_error << " rad (" 
              << (max_error * 180.0f / 3.14159f) << " deg) at " 
              << joint_names[max_error_joint] << std::endl;
}

/**
 * @brief Main function - executes automated punch sequence on Unitree G1 robot
 * 
 * @param argc Number of command-line arguments
 * @param argv Array of command-line arguments:
 *   - argv[1]: Network interface (required, e.g., "eth0", "enp0s1")
 *   - argv[2]: Move duration in seconds (optional, default=1.0)
 *   - argv[3]: Hold duration in seconds (optional, default=0.5)
 *   - argv[4]: Number of cycles to repeat (optional, default=1)
 * 
 * @return 0 on successful completion
 */
int main(int argc, char const *argv[]) {
    // Validate command-line arguments
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <network_interface> [move_duration] [hold_duration] [cycles]" << std::endl;
        std::cout << "Example: " << argv[0] << " eth0 1.0 0.5 3" << std::endl;
        std::cout << "\nDefaults: move_duration=1.0s, hold_duration=0.5s, cycles=1" << std::endl;
        std::cout << "\nRuns automatically without ENTER prompts!" << std::endl;
        exit(-1);
    }
    
    // Parse optional timing parameters with defaults
    float move_duration = 1.0f;  // Time to transition between poses (seconds)
    float hold_duration = 0.5f;  // Time to hold each pose (seconds)
    int num_cycles = 1;          // Number of complete punch sequences to perform
    
    if (argc >= 3) move_duration = std::stof(argv[2]);  // Override move duration if provided
    if (argc >= 4) hold_duration = std::stof(argv[3]);  // Override hold duration if provided
    if (argc >= 5) num_cycles = std::stoi(argv[4]);     // Override cycle count if provided
    
    // Print configuration summary
    std::cout << "\n=== Automatic 3-Pose Test ===" << std::endl;
    std::cout << "Network: " << argv[1] << std::endl;
    std::cout << "Move duration: " << move_duration << " seconds" << std::endl;
    std::cout << "Hold duration: " << hold_duration << " seconds" << std::endl;
    std::cout << "Cycles: " << num_cycles << std::endl;
    std::cout << "Joints: 13 (10 arm + 3 waist)" << std::endl;
    std::cout << "\nSequence: Fight Guard -> Punch Ready -> Punch Extended -> Fight Guard (repeat)" << std::endl;
    std::cout << "===========================\n" << std::endl;
    
    // Initialize DDS communication system for the specified network interface
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    
    // Set up publisher for sending arm control commands
    unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> arm_sdk_publisher;
    unitree_hg::msg::dds_::LowCmd_ msg;  // Command message to be published
    
    // Create and initialize the command publisher
    arm_sdk_publisher.reset(
        new unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(kTopicArmSDK));
    arm_sdk_publisher->InitChannel();
    
    // Set up subscriber for receiving robot state feedback
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> low_state_subscriber;
    unitree_hg::msg::dds_::LowState_ state_msg;  // State message buffer (updated by callback)
    
    // Create and initialize the state subscriber with callback
    low_state_subscriber.reset(
        new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(kTopicState));
    low_state_subscriber->InitChannel([&](const void *msg_ptr) {
        // Callback function: copies incoming state message to local buffer
        auto s = (const unitree_hg::msg::dds_::LowState_*)msg_ptr;
        memcpy(&state_msg, s, sizeof(unitree_hg::msg::dds_::LowState_));
    }, 1);  // Priority level = 1
    
    // Control parameters for PD (Proportional-Derivative) position control
    float weight = 0.f;          // Control weight: 0=disabled, 1=full control (ramped gradually)
    float weight_rate = 0.2f;    // Rate of weight change per second (smooth enable/disable)
    float kp = 60.f;             // Proportional gain (position error feedback)
    float kd = 1.5f;             // Derivative gain (velocity damping)
    float control_dt = 0.02f;    // Control loop period: 20ms = 50Hz update rate
    float delta_weight = weight_rate * control_dt;  // Weight increment per control step
    
    // Calculate sleep duration for control loop timing
    auto sleep_time = std::chrono::milliseconds(static_cast<int>(control_dt * 1000));
    
    // Brief pause to allow subscriber to receive initial state messages
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Read initial joint positions from robot state feedback
    std::array<float, 13> current_pose;
    std::cout << "Reading initial joint positions..." << std::endl;
    for (int i = 0; i < 13; ++i) {
        // Extract position (q) for each controlled joint from state message
        current_pose[i] = state_msg.motor_state().at(arm_joints[i]).q();
    }
    
    // Wait for user confirmation before starting motion
    std::cout << "\nPress ENTER to start automatic sequence..." << std::endl;
    std::cin.get();
    
    // Enable control gradually by ramping up weight from 0 to 1
    // This provides a smooth transition and prevents sudden jerky movements
    std::cout << "Enabling arm control..." << std::endl;
    int enable_steps = static_cast<int>(1.0f / delta_weight);  // Number of steps to reach full control
    
    for (int i = 0; i < enable_steps; ++i) {
        // Gradually increase control weight (clamped to 1.0)
        weight = std::min(weight + delta_weight, 1.0f);
        msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);  // Set control weight
        
        // Command all joints to hold current position during enable ramp
        for (int j = 0; j < 13; ++j) {
            msg.motor_cmd().at(arm_joints[j]).q(current_pose[j]);  // Target position
            msg.motor_cmd().at(arm_joints[j]).dq(0);               // Target velocity (0 = hold)
            msg.motor_cmd().at(arm_joints[j]).kp(kp);              // Position gain
            msg.motor_cmd().at(arm_joints[j]).kd(kd);              // Damping gain
            msg.motor_cmd().at(arm_joints[j]).tau(0);              // Feedforward torque (unused)
        }
        
        // Publish command and wait for next control cycle
        arm_sdk_publisher->Write(msg);
        std::this_thread::sleep_for(sleep_time);
    }
    
    std::cout << "Arm control enabled!\n" << std::endl;
    
    /**
     * @brief Lambda function to smoothly transition joints to a target pose
     * 
     * Uses linear interpolation to create smooth motion between current and target positions.
     * After reaching target, reads actual position and optionally prints comparison.
     * 
     * @param target Array of 13 target joint angles (radians)
     * @param pose_name Descriptive name for logging
     * @param show_details Whether to print detailed position comparison (default: true)
     */
    auto move_to_pose = [&](const std::array<float, 13>& target, const std::string& pose_name, bool show_details = true) {
        std::cout << "Moving to " << pose_name << "..." << std::endl;
        
        // Calculate number of control steps for this movement
        int steps = static_cast<int>(move_duration / control_dt);
        std::array<float, 13> start_pose = current_pose;  // Capture starting position
        
        // Execute smooth linear interpolation from start to target
        for (int step = 0; step <= steps; ++step) {
            // Calculate interpolation ratio: 0.0 at start, 1.0 at end
            float ratio = static_cast<float>(step) / steps;
            
            // Compute and command interpolated position for each joint
            for (int j = 0; j < 13; ++j) {
                // Linear interpolation: pos = start + (target - start) * ratio
                float pos = start_pose[j] + (target[j] - start_pose[j]) * ratio;
                msg.motor_cmd().at(arm_joints[j]).q(pos);    // Set target position
                msg.motor_cmd().at(arm_joints[j]).dq(0);     // Zero target velocity
                msg.motor_cmd().at(arm_joints[j]).kp(kp);    // Position gain
                msg.motor_cmd().at(arm_joints[j]).kd(kd);    // Damping gain
                msg.motor_cmd().at(arm_joints[j]).tau(0);    // No feedforward torque
            }
            
            // Send command and maintain control loop timing
            arm_sdk_publisher->Write(msg);
            std::this_thread::sleep_for(sleep_time);
        }
        
        // Update internal state to reflect new position
        current_pose = target;
        
        // Allow time for joints to settle at target position
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Read actual achieved positions from robot feedback
        std::array<float, 13> actual_pose;
        for (int i = 0; i < 13; ++i) {
            actual_pose[i] = state_msg.motor_state().at(arm_joints[i]).q();
        }
        
        // Print detailed comparison if requested (typically only on first cycle)
        if (show_details) {
            print_pose_comparison(pose_name + " - Reached", actual_pose, target);
        }
        
        // Hold the pose for the specified duration
        int hold_steps = static_cast<int>(hold_duration / control_dt);
        for (int i = 0; i < hold_steps; ++i) {
            arm_sdk_publisher->Write(msg);  // Continue sending last command
            std::this_thread::sleep_for(sleep_time);
        }
    };
    
    // Execute the complete punch sequence for the specified number of cycles
    std::cout << "=== Starting Automatic Sequence ===" << std::endl;
    
    for (int cycle = 0; cycle < num_cycles; ++cycle) {
        std::cout << "\n--- Cycle " << (cycle + 1) << "/" << num_cycles << " ---" << std::endl;
        
        // Punch sequence: Guard -> Ready -> Extended -> Guard
        move_to_pose(pose1_target, "Fight Guard Pose", cycle == 0);      // Starting stance
        move_to_pose(pose2_target, "Punch Ready Pose", cycle == 0);      // Chamber the punch
        move_to_pose(pose3_target, "Punch Extended Pose", cycle == 0);   // Throw the punch
        move_to_pose(pose1_target, "Fight Guard (return)", false);       // Return to guard
        // Note: Only show detailed comparison on first cycle to reduce console spam
    }
    
    std::cout << "\nSequence complete!" << std::endl;
    
    // Disable control gradually by ramping down weight from 1 to 0
    // This ensures smooth handoff back to the robot's internal controllers
    std::cout << "Disabling arm control..." << std::endl;
    while (weight > 0.01f) {  // Continue until weight is nearly zero
        weight -= delta_weight;  // Decrement weight
        weight = std::max(weight, 0.f);  // Clamp to zero (avoid negative)
        msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(weight);  // Update control weight
        arm_sdk_publisher->Write(msg);
        std::this_thread::sleep_for(sleep_time);
    }
    
    // Send final command with weight explicitly set to zero
    msg.motor_cmd().at(JointIndex::kNotUsedJoint).q(0);
    arm_sdk_publisher->Write(msg);
    
    std::cout << "Done!" << std::endl;
    
    return 0;  // Exit successfully
}
