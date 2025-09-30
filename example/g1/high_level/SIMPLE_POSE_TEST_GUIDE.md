# Simple 3-Pose Test Tool

A simplified debugging tool for testing arm poses on the G1 robot.

## Purpose

This tool is designed to:
1. Test exactly 3 poses in sequence
2. Show detailed comparison between commanded and actual positions
3. Help debug why poses from `g1_arm_pose_tuner` might not be reached
4. Provide clear visibility into position errors

## Workflow

### Step 1: Use the pose tuner to create your poses

```bash
./bin/g1_arm_pose_tuner <network_interface>
```

Example workflow in the tuner:
1. Enable arms
2. Adjust joints to desired position
3. Save pose with: `s pose_name`
4. Copy the array output that looks like:
   ```cpp
   std::array<float, 14> pose_name_target = {
       -0.922f, 0.235f, -0.102f, -0.504f,
       -0.357f, 0.0f, 0.0f,
       -0.568f, -0.150f, 0.109f, -0.550f,
       0.008f, 0.0f, 0.0f
   };
   ```

### Step 2: Edit the test file with your poses

Open `../example/g1/high_level/g1_simple_pose_test.cpp` and find this section:

```cpp
// ===== EDIT YOUR POSES HERE =====
// Paste the output from g1_arm_pose_tuner here

// Pose 1: Initial/Zero pose
std::array<float, 14> pose1_target = {
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f
};

// Pose 2: Example pose (replace with your tuned pose)
std::array<float, 14> pose2_target = {
    -0.922f, 0.235f, -0.102f, -0.504f,
    ...
};
```

Paste your tuned poses over the example poses.

### Step 3: Rebuild

```bash
cd /home/unitree/git-repo/unitree_sdk2/build
make -j$(nproc)
```

### Step 4: Run the test

```bash
./bin/g1_simple_pose_test <network_interface> [duration]
```

Examples:
```bash
./bin/g1_simple_pose_test eth0          # 2 second moves (default)
./bin/g1_simple_pose_test eth0 3.0      # 3 second moves (slower)
```

## Output

The tool will show you:

```
Pose 2 - Reached:
Joint                | Target    | Actual    | Error     
---------------------+-----------+-----------+-----------
LeftShoulderPitch    |   -0.9220 |   -0.9180 |    0.0040 
LeftShoulderRoll     |    0.2350 |    0.2330 |    0.0020 
...
RightElbowRoll       |    0.0080 |    0.1250 |    0.1170 <!>

Max error: 0.117 rad (6.7 deg) at RightElbowRoll
```

The `<!>` marker indicates joints with error > 0.1 radians.

## Debugging Tips

### If poses aren't being reached:

1. **Check for large errors in specific joints**
   - Some joints may have physical limits or obstacles
   - Try reducing the target angle for those joints

2. **Increase movement duration**
   - Run with longer duration: `./bin/g1_simple_pose_test eth0 5.0`
   - Slower movements give joints more time to settle

3. **Compare with tuner behavior**
   - The tuner uses the same control approach
   - If it works in the tuner but not here, check:
     - Are the pose arrays copied correctly?
     - Is the movement duration too short?

4. **Check joint order**
   - Make sure the array order matches:
     ```
     [0-6]:  Left arm (shoulder pitch, roll, yaw, elbow pitch, roll, wrist pitch, yaw)
     [7-13]: Right arm (same order)
     ```

5. **Test incrementally**
   - Start with pose1 = all zeros
   - Set pose2 to small angles (e.g., 0.2 rad)
   - Verify it works before trying larger angles

## Differences from g1_fight_pose_arm_sdk_tunable

- **No velocity ramping**: Moves linearly from start to target
- **No settling detection**: Just moves for fixed duration
- **Shows actual vs target**: Clear visibility of what was achieved
- **Step-by-step**: You control when each pose executes

This makes it easier to isolate and debug issues!
