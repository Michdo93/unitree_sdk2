# G1 Fight Poses - Complete Development Guide

This document explains step-by-step how we created a dynamic fighting pose system for the Unitree G1 humanoid robot, including two different programs for various use cases.

## Table of Contents
1. [Project Overview](#project-overview)
2. [System Architecture](#system-architecture)
3. [Core Components](#core-components)
4. [Two Programs Created](#two-programs-created)
5. [Step-by-Step Development Process](#step-by-step-development-process)
6. [Technical Implementation Details](#technical-implementation-details)

---

## Project Overview

### Goal
Create a dynamic fighting pose system for the Unitree G1 robot that demonstrates:
- Realistic fighting stances and movements
- Smooth transitions between poses
- Fast, explosive punch sequences
- Real-time pose editing capabilities

### Final Result
Two programs:
1. **Fixed sequence** with optimized timing
2. **Pose-by-pose editor** for individual pose refinement

---

## System Architecture

### Hardware Components
- **Unitree G1 Robot**: 29 motors total, 14 arm motors (7 per arm)
- **Network Interface**: Ethernet connection for DDS communication
- **Control Frequency**: 500Hz (2ms control loop)

### Software Stack
```
┌─────────────────────────────────────┐
│           User Programs             │
│  (fight_pose_example, pose_editor)  │
├─────────────────────────────────────┤
│         Unitree SDK2                │
│    (DDS Communication Layer)        │
├─────────────────────────────────────┤
│       Robot Control System         │
│    (Low-level motor control)        │
├─────────────────────────────────────┤
│           G1 Hardware               │
│     (Motors, Sensors, IMU)          │
└─────────────────────────────────────┘
```

---

## Core Components

### 1. Joint Mapping
```cpp
enum G1JointValidIndex {
  LeftShoulderPitch = 15,   // Raise/lower left arm
  LeftShoulderRoll = 16,    // Move left arm in/out
  LeftShoulderYaw = 17,     // Rotate left shoulder
  LeftElbow = 18,           // Bend left elbow
  LeftWristRoll = 19,       // Rotate left wrist
  LeftWristPitch = 20,      // Pitch left wrist
  LeftWristYaw = 21,        // Yaw left wrist
  
  RightShoulderPitch = 22,  // Mirror for right arm
  RightShoulderRoll = 23,
  RightShoulderYaw = 24,
  RightElbow = 25,
  RightWristRoll = 26,
  RightWristPitch = 27,
  RightWristYaw = 28
};
```

### 2. Pose Definitions
Each pose is defined as a struct with joint angles in radians:

```cpp
struct FightPose {
  // Left arm - defensive guard
  static constexpr double left_shoulder_pitch = -0.9;  // Raised
  static constexpr double left_shoulder_roll = 0.2;    // Outward
  static constexpr double left_shoulder_yaw = -0.1;    // Slight rotation
  static constexpr double left_elbow = -0.4;           // Bent
  static constexpr double left_wrist_roll = -0.5;      // Rotated
  // ... (all 14 joint angles)
};
```

### 3. Control Loop Architecture
```cpp
class G1FightExample {
private:
  double time_;                    // Global time counter
  double control_dt_;              // 2ms control period
  double stage1_duration_;         // Fight guard timing
  double stage2_duration_;         // Punch ready timing
  double stage3_duration_;         // Punch extended timing
  double stage4_duration_;         // Return timing
  double pause_duration_;          // Pause timing
  
  // DDS Communication
  ChannelPublisherPtr<LowCmd_> lowcmd_publisher_;
  ChannelSubscriberPtr<LowState_> lowstate_subscriber_;
  
  // Thread-safe data buffers
  DataBuffer<MotorState> motor_state_buffer_;
  DataBuffer<MotorCommand> motor_command_buffer_;
};
```

---

## Two Programs Created

### 1. g1_fight_pose_example.cpp
**Purpose**: Fixed fighting sequence with optimized timing

**Features**:
- 5-stage sequence: Fight Guard → Punch Ready → Punch Extended → Fight Guard → Pause
- Continuous cycling


### 2. g1_pose_editor.cpp
**Purpose**: Individual pose refinement and testing

**Features**:
- Focus on one pose at a time
- Predefined pose library (zero, fight_guard, punch_ready, punch_extended, custom)
- Smooth transitions between poses
- Real-time joint angle adjustment

**Best for**: Pose development, fine-tuning individual positions

---

## Step-by-Step Development Process

### Step 1: Understanding the Base System
1. **Analyzed existing dual arm example**:
   ```bash
   cd /home/rodrigo/git-repo/unitree_sdk2/example/g1/low_level
   ls  # Found g1_dual_arm_example.cpp
   ```

2. **Studied the code structure**:
   - DDS communication pattern
   - Motor control architecture
   - Thread management
   - Data buffer system

3. **Identified key components**:
   - 29 total motors, arms are motors 15-28
   - 500Hz control loop (2ms periods)
   - PD control with configurable gains
   - CRC validation for safety

### Step 2: Creating the First Fighting Program

1. **Copied base file**:
   ```cpp
   // Started with g1_dual_arm_example.cpp as template
   cp g1_dual_arm_example.cpp g1_fight_pose_example.cpp
   ```

2. **Defined fighting poses**:
   ```cpp
   // Replaced generic poses with fighting-specific ones
   struct FightPose {
     // Defensive guard position with raised arms
   };
   
   struct PunchReadyPose {
     // Pre-punch position with coiled right arm
   };
   
   struct PunchPose {
     // Extended punch with full arm extension
   };
   ```

3. **Implemented 5-stage sequence**:
   - Stage 1: Transition to fight guard
   - Stage 2: Move to punch ready position
   - Stage 3: Execute punch extension
   - Stage 4: Return to fight guard
   - Stage 5: Pause before next cycle

### Step 3: Timing Optimization

1. **Initial timing** (too slow):
   ```cpp
   stage1_duration_(3.0),  // Fight guard
   stage2_duration_(4.0),  // Punch ready  
   stage3_duration_(2.0),  // Punch extended
   stage4_duration_(2.0),  // Return
   pause_duration_(1.0);   // Pause
   ```

2. **Speed increase** (3x faster):
   ```cpp
   stage1_duration_(1.0),
   stage2_duration_(1.33),
   stage3_duration_(0.67),
   stage4_duration_(0.67),
   pause_duration_(0.33);
   ```


### Step 4: Creating Interactive Versions

1. **Pose editor** (g1_pose_editor.cpp):
   - Single pose focus
   - Predefined pose library
   - Smooth pose switching

### Step 5: Build System Integration

**Added to CMakeLists.txt**:
```cmake
add_executable(g1_fight_pose_example low_level/g1_fight_pose_example.cpp)
target_link_libraries(g1_fight_pose_example PRIVATE unitree_sdk2 yaml-cpp)

add_executable(g1_fight_pose_interactive low_level/g1_fight_pose_interactive.cpp)
target_link_libraries(g1_fight_pose_interactive PRIVATE unitree_sdk2 yaml-cpp)

add_executable(g1_pose_editor low_level/g1_pose_editor.cpp)
target_link_libraries(g1_pose_editor PRIVATE unitree_sdk2 yaml-cpp)
```

---

## Technical Implementation Details

### DDS Communication Pattern

1. **Publisher Setup**:
   ```cpp
   lowcmd_publisher_.reset(
       new ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>(HG_CMD_TOPIC));
   lowcmd_publisher_->InitChannel();
   ```

2. **Subscriber Setup**:
   ```cpp
   lowstate_subscriber_.reset(
       new ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(HG_STATE_TOPIC));
   lowstate_subscriber_->InitChannel(
       std::bind(&G1FightExample::LowStateHandler, this, std::placeholders::_1), 1);
   ```

3. **Thread Management**:
   ```cpp
   command_writer_ptr_ = CreateRecurrentThreadEx(
       "command_writer", UT_CPU_ID_NONE, 2000,
       &G1FightExample::LowCommandWriter, this);
   
   control_thread_ptr_ = CreateRecurrentThreadEx(
       "control", UT_CPU_ID_NONE, 2000, 
       &G1FightExample::Control, this);
   ```

### Thread-Safe Data Handling

```cpp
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

private:
  std::shared_ptr<T> data;
  std::shared_mutex mutex;
};
```

### Smooth Interpolation

```cpp
double interpolate(double start, double end, double ratio) {
  return start + (end - start) * ratio;
}

// Usage in control loop
double ratio = std::clamp(stage_time / stage_duration, 0.0, 1.0);
motor_command.q_target = interpolate(current_angle, target_angle, ratio);
```

### Safety Features

1. **CRC Validation**:
   ```cpp
   if (low_state.crc() != Crc32Core((uint32_t *)&low_state, 
                                    (sizeof(low_state) >> 2) - 1)) {
     std::cout << "low_state CRC Error" << std::endl;
     return;
   }
   ```

2. **Motion Service Management**:
   ```cpp
   while(queryMotionStatus()) {
     std::cout << "Try to deactivate the motion control-related service." << std::endl;
     int32_t ret = msc->ReleaseMode();
     if (ret == 0) {
       std::cout << "ReleaseMode succeeded." << std::endl;
     }
     sleep(5);
   }
   ```

3. **Motor Type-Specific Gains**:
   ```cpp
   float GetMotorKp(MotorType type) {
     switch (type) {
       case GearboxS: return 40;
       case GearboxM: return 40; 
       case GearboxL: return 100;
     }
   }
   ```

### YAML Configuration System

**File Structure**:
```yaml
# Pose name selector
pose_name: "punch_ready"

# Transition timing
transition_time: 1.0

# Joint angles in radians
current_pose:
  left_arm:
    shoulder_pitch: -0.9
    shoulder_roll: 0.2
    # ... all joints
  right_arm:
    shoulder_pitch: 0.3
    shoulder_roll: -0.7
    # ... all joints
```

**Runtime Monitoring**:
```cpp
void loadConfiguration() {
  auto write_time = std::filesystem::last_write_time(config_file_path_);
  if (write_time == last_config_write_time_) {
    return; // No changes
  }
  
  YAML::Node config = YAML::LoadFile(config_file_path_);
  // Parse and apply changes...
}
```

---

### Building the Programs

```bash
cd /home/rodrigo/git-repo/unitree_sdk2/build
make -j4

# Verify builds
ls bin/ | grep pose
# Should show:
# g1_fight_pose_example
# g1_fight_pose_interactive  
# g1_pose_editor
```

---


## Conclusion

This fighting pose system demonstrates:
- **Robust real-time control** at 500Hz
- **Flexible configuration** through YAML files
- **Thread-safe architecture** for reliable operation
- **Smooth motion interpolation** for natural movement
- **Comprehensive safety features** for reliable operation

The two programs provide different levels of control:
- **Fixed sequence** for demonstrations
- **Pose editor** for detailed refinement

The system can be easily extended with additional poses, different timing profiles, or more complex movement sequences.

---

## File Structure Summary

```
unitree_sdk2/
├── example/g1/low_level/
│   ├── g1_fight_pose_example.cpp     # Fixed fighting sequence
│   └── g1_pose_editor.cpp            # Single pose editor
├── build/bin/
│   ├── g1_fight_pose_example         # Compiled executables
│   └── g1_pose_editor
└── fight_poses.md                    # This documentation

# Runtime configuration files (created automatically):
current_pose.yaml                    # For pose editor
```


