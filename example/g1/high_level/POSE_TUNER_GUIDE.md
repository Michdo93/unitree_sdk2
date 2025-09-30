# G1 Arm Pose Tuner Guide

## Problem: Getting Exact Poses from Low-Level Example

When the arm SDK version doesn't reach the same positions as the low-level version, you need a way to:
1. Capture the exact joint positions from the low-level example
2. Or manually tune poses to your liking
3. Save them in the proper format for the tunable example

## Solution: Interactive Pose Tuner

`g1_arm_pose_tuner` is an interactive CLI tool that lets you:
- ✅ Read current arm positions (e.g., from a running low-level example)
- ✅ Manually adjust each joint incrementally
- ✅ Save poses as copy-paste-ready C++ code
- ✅ Test poses in real-time on the robot

## Quick Start

```bash
cd /home/unitree/git-repo/unitree_sdk2/build
./bin/g1_arm_pose_tuner eth0
```

## Method 1: Capture from Low-Level Example (EASIEST!)

### Step 1: Run the low-level example
In terminal 1:
```bash
./bin/g1_fight_pose_example eth0
```

Wait for it to reach the pose you want to capture.

### Step 2: Start the tuner
In terminal 2:
```bash
./bin/g1_arm_pose_tuner eth0
# Press ENTER when prompted
```

### Step 3: Read and save the pose
```
> read
> s FightPose
```

The output will be:
```cpp
// FightPose
Current pose values:
  LeftShoulderPitch    = -0.900f;
  LeftShoulderRoll     =  0.200f;
  ...

std::array<float, 14> FightPose_target = {
    -0.900f, 0.200f, -0.100f, -0.400f,
    -0.500f, 0.000f, 0.000f,
    -0.700f, -0.200f, 0.000f, -0.200f,
    0.500f, 0.000f, 0.000f
};
```

### Step 4: Copy-paste into your code
Open `g1_fight_pose_arm_sdk_tunable.cpp` and replace the target arrays!

## Method 2: Manual Tuning

### Basic Workflow
```bash
./bin/g1_arm_pose_tuner eth0
# Press ENTER to enable

# Select a joint (e.g., right shoulder pitch = 7)
> 7

# Make large adjustments
> +++      # +0.2 rad
> ---      # -0.2 rad

# Medium adjustments
> +        # +0.05 rad
> -        # -0.05 rad

# Fine adjustments
> ++       # +0.01 rad
> --       # -0.01 rad

# Check all values
> list

# Save when satisfied
> s MyCustomPose
```

## All Commands

| Command | Description | Example |
|---------|-------------|---------|
| `0-13` | Select joint by index | `7` (right shoulder pitch) |
| `+` | Increase by 0.05 rad (~3°) | `+` |
| `-` | Decrease by 0.05 rad | `-` |
| `++` | Increase by 0.01 rad (~0.6°) | `++` |
| `--` | Decrease by 0.01 rad | `--` |
| `+++` | Increase by 0.2 rad (~11°) | `+++` |
| `---` | Decrease by 0.2 rad | `---` |
| `list` | Show all joint values | `list` |
| `s <name>` | Save pose with name | `s FightPose` |
| `read` | Read current robot position | `read` |
| `zero` | Move to zero position | `zero` |
| `help` | Show command help | `help` |
| `quit` | Exit safely (disables arms) | `quit` |

## Joint Index Reference

```
Left Arm:
  0  - LeftShoulderPitch   (up/down)
  1  - LeftShoulderRoll    (out/in)
  2  - LeftShoulderYaw     (rotation)
  3  - LeftElbowPitch      (bend)
  4  - LeftElbowRoll       (twist)
  5  - LeftWristPitch      (up/down)
  6  - LeftWristYaw        (rotation)

Right Arm:
  7  - RightShoulderPitch  (up/down)
  8  - RightShoulderRoll   (out/in)
  9  - RightShoulderYaw    (rotation)
  10 - RightElbowPitch     (bend)
  11 - RightElbowRoll      (twist)
  12 - RightWristPitch     (up/down)
  13 - RightWristYaw       (rotation)
```

## Complete Example Session

```bash
$ ./bin/g1_arm_pose_tuner eth0

============================================
       G1 ARM POSE TUNER
============================================

Press ENTER to enable arm control...
[Press ENTER]

> help
[Shows all commands]

> list
Current joint values:
  [0] LeftShoulderPitch    = 0.000 rad
  [1] LeftShoulderRoll     = 0.000 rad
  ...

> 7
Selected joint [7]: RightShoulderPitch (current: 0.000 rad)

> +++
RightShoulderPitch = 0.200 rad

> +
RightShoulderPitch = 0.250 rad

> 10
Selected joint [10]: RightElbowPitch (current: 0.000 rad)

> ---
RightElbowPitch = -0.200 rad

> list
[Shows all updated values]

> s PunchReadyPose
[Prints code to copy]

> quit
Disabling arm control...
Goodbye!
```

## Tips

### 1. Start from Current Position
The tuner automatically reads the current arm position when it starts, so if the robot is already in a pose you like, just run the tuner and save it!

### 2. Incremental Tuning
- Start with large adjustments (`+++`/`---`)
- Refine with medium (`+`/`-`)
- Fine-tune with (`++`/`--`)

### 3. Save Multiple Poses
```bash
> s FightPose
[adjust arms]
> s PunchReadyPose
[adjust arms]
> s PunchPose
```

Each `s` command prints independent code you can copy.

### 4. Compare with Low-Level
Run both the low-level example and the tuner simultaneously:
- Terminal 1: Low-level example reaches a pose
- Terminal 2: Tuner reads it with `read` command
- Compare values to see differences!

### 5. Zero Position Reset
If you get lost, type `zero` to return all joints to zero, then start over.

## Workflow: Match Low-Level Example Exactly

```bash
# Terminal 1: Run low-level example
./bin/g1_fight_pose_example eth0
# Let it cycle through poses

# Terminal 2: Capture each pose
./bin/g1_arm_pose_tuner eth0

# When low-level reaches "Fight Pose":
> read
> s FightPose

# When it reaches "Punch Ready":
> read  
> s PunchReadyPose

# When it reaches "Punch Extended":
> read
> s PunchPose

# Now you have all three poses in exact low-level format!
```

## Updating the Tunable Example

After capturing poses, edit `g1_fight_pose_arm_sdk_tunable.cpp`:

```cpp
// Replace these arrays with your captured values:
std::array<float, 14> fight_pose_target = {
    // Paste from tuner output
    -0.900f, 0.200f, -0.100f, -0.400f,
    -0.500f, 0.000f, 0.000f,
    -0.700f, -0.200f, 0.000f, -0.200f,
    0.500f, 0.000f, 0.000f
};

std::array<float, 14> punch_ready_target = {
    // Paste from tuner output
    ...
};

std::array<float, 14> punch_pose_target = {
    // Paste from tuner output
    ...
};
```

Then rebuild:
```bash
cd /home/unitree/git-repo/unitree_sdk2/build
make g1_fight_pose_arm_sdk_tunable
```

## Safety

- The tuner enables/disables arm control smoothly with weight ramping
- Always use `quit` to exit (not Ctrl+C) for safe shutdown
- Movements are applied immediately, so make small adjustments first
- The robot must be stable (sitting or supported) during tuning

## Files

- Binary: `build/bin/g1_arm_pose_tuner`
- Source: `example/g1/high_level/g1_arm_pose_tuner.cpp`
- Target file: `example/g1/high_level/g1_fight_pose_arm_sdk_tunable.cpp`
