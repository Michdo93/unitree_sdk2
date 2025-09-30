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

---

## Problem: Reduced Motion in Arm SDK Version

The arm SDK version shows **reduced/limited motion** compared to the low-level version due to **velocity limiting**.

### Root Cause Analysis

```
Original settings:
- max_joint_velocity = 0.5 rad/s
- control_dt = 0.02s (50 Hz)
- max_joint_delta = 0.5 * 0.02 = 0.01 rad per step

Stage durations:
- Stage 1 (fight pose): 2.0s = 100 steps → max travel: 1.0 rad
- Stage 2 (punch ready): 1.5s = 75 steps → max travel: 0.75 rad
- Stage 3 (punch): 0.8s = 40 steps → max travel: 0.4 rad
```

**Problem**: If a joint needs to move 1.3 rad in 0.8s, but can only move 0.4 rad, it will only reach ~31% of the target position!

## Solution: Tunable Version

Use `g1_fight_pose_arm_sdk_tunable` which provides:

### 1. **Increased Velocity Limit** (default: 2.0 rad/s)
```bash
# Default: 4x faster than original
./g1_fight_pose_arm_sdk_tunable eth0

# Even faster for more exaggerated motion
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 3.0

# Match low-level (minimal velocity limiting)
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 100.0
```

### 2. **Longer Stage Durations**
```bash
# Give more time to reach target positions
./g1_fight_pose_arm_sdk_tunable eth0 --stage1-time 3.0 --stage2-time 2.0 --stage3-time 1.5
```

### 3. **Angle Multiplier** (for testing exaggeration)
```bash
# Make movements 20% more exaggerated
./g1_fight_pose_arm_sdk_tunable eth0 --multiplier 1.2

# Make movements 50% more exaggerated
./g1_fight_pose_arm_sdk_tunable eth0 --multiplier 1.5
```

### 4. **Debug Mode** (see target joint angles)
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --debug
```

## Finding the Right Settings

### Step 1: Start with defaults
```bash
./g1_fight_pose_arm_sdk_tunable eth0
```
This uses:
- velocity: 2.0 rad/s
- stage1: 3.0s, stage2: 2.0s, stage3: 1.5s, stage4: 2.5s

### Step 2: If motion is still too small, increase velocity
```bash
# Try progressively higher velocities
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 3.0
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 5.0
```

### Step 3: Or give more time
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --stage3-time 3.0
```

### Step 4: Test with multiplier
```bash
# See what 1.2x looks like
./g1_fight_pose_arm_sdk_tunable eth0 --multiplier 1.2 --debug
```

### Step 5: Combine for maximum effect
```bash
./g1_fight_pose_arm_sdk_tunable eth0 \
  --velocity 3.0 \
  --multiplier 1.3 \
  --stage1-time 3.5 \
  --stage3-time 2.0 \
  --cycles 1 \
  --debug
```

## Quick Reference

### All Options
```
--velocity <rad/s>        Max joint velocity [default: 2.0]
--multiplier <factor>     Angle multiplier [default: 1.0]
--stage1-time <sec>       Move to fight pose [default: 3.0]
--stage2-time <sec>       Move to punch ready [default: 2.0]
--stage3-time <sec>       Throw punch [default: 1.5]
--stage4-time <sec>       Return to fight [default: 2.5]
--pause-time <sec>        Pause duration [default: 1.0]
--cycles <num>            Number of cycles [default: 3]
--debug                   Print joint positions
```

### Recommended Starting Points

**Conservative (safe, smooth)**:
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 2.0
```

**Moderate (balanced)**:
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 3.0 --stage3-time 2.0
```

**Aggressive (fast, exaggerated)**:
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 5.0 --multiplier 1.2
```

**Match low-level behavior (minimal limiting)**:
```bash
./g1_fight_pose_arm_sdk_tunable eth0 --velocity 10.0
```

## Understanding the Math

```
Joint Travel Distance = max_joint_delta * num_steps
                      = (max_velocity * dt) * (duration / dt)
                      = max_velocity * duration

Example with velocity=2.0 rad/s and stage3=1.5s:
Max travel = 2.0 * 1.5 = 3.0 rad (171 degrees)

This is enough for most movements!
```

## Safety Notes

- Start with lower velocities and test
- Higher velocities = more jerky motion (but reaches targets)
- Lower velocities = smoother motion (but may not reach targets)
- The tunable version helps you find the sweet spot!
