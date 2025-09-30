# G1 Fight Pose - High Level Arm SDK Version

## Overview
This is a translation of `g1_fight_pose_example.cpp` (low-level) to use the high-level arm SDK approach, following the pattern from `g1_arm5_sdk_dds_example.cpp`.

## Key Differences from Low-Level Version

### 1. **Topic Communication**
- **Low-level**: Uses `rt/lowcmd` topic with full motor control
- **High-level (Arm SDK)**: Uses `rt/arm_sdk` topic for arm-only control

### 2. **Motion Switcher**
- **Low-level**: Requires deactivating sport mode via `MotionSwitcherClient`
- **High-level (Arm SDK)**: No motion switcher needed - can run while robot is in other modes

### 3. **Weight Control**
- **Low-level**: Not used
- **High-level (Arm SDK)**: Uses `kNotUsedJoint` (index 29) to set weight (0.0 to 1.0)
  - Weight ramps up during initialization
  - Weight ramps down during shutdown
  - Provides smooth transitions between SDK control and other control modes

### 4. **CRC Calculation**
- **Low-level**: Requires CRC32 calculation for message integrity
- **High-level (Arm SDK)**: No CRC calculation needed

### 5. **Control Approach**
- **Low-level**: Direct PD control with Kp/Kd gains based on motor type
- **High-level (Arm SDK)**: Simplified with fixed Kp=60, Kd=1.5
- **Both**: Use velocity limiting via `max_joint_delta` for smooth motion

### 6. **Joint Control**
- **Low-level**: Controls all 29 motors (legs stay at current position)
- **High-level (Arm SDK)**: Only controls 14 arm joints (7 per arm including wrists)

### 7. **Threading Model**
- **Low-level**: Uses custom recurrent threads for control loop and command writing
- **High-level (Arm SDK)**: Simple main loop with `std::this_thread::sleep_for()`

## Movement Sequence
Both versions perform the same fight pose sequence:
1. **Stage 1**: Move to fight guard pose (2.0s)
2. **Stage 2**: Move to punch ready pose (1.5s)
3. **Stage 3**: Throw punch (extended) (0.8s)
4. **Stage 4**: Return to fight guard pose (1.5s)
5. **Stage 5**: Pause (1.0s)
6. Repeat for 3 cycles total

## Building
The example is already added to `example/g1/CMakeLists.txt`:

```cmake
add_executable(g1_fight_pose_arm_sdk_example high_level/g1_fight_pose_arm_sdk_example.cpp)
target_link_libraries(g1_fight_pose_arm_sdk_example unitree_sdk2)
```

## Running
```bash
# From build directory
./g1_fight_pose_arm_sdk_example <network_interface>

# Example
./g1_fight_pose_arm_sdk_example eth0
```

## Advantages of Arm SDK Approach
1. **Simpler**: No need to manage motion switcher or CRC
2. **Safer**: Can run alongside other robot modes without conflicts
3. **More flexible**: Only controls arms, leaving legs for other controllers
4. **Easier to use**: Less boilerplate code required

## When to Use Which Version?
- **Use Arm SDK (high-level)**: When you only need arm control and want simplicity
- **Use low-level**: When you need full-body control or precise low-level motor commands
