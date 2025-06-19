# Unitree SDK2 Robot Control Modes

This document provides code snippets and documentation for controlling Unitree robots using the SDK2, specifically focusing on the programmatic equivalents of remote control button combinations.

## Table of Contents
- [Overview](#overview)
- [Remote Control Button Mappings](#remote-control-button-mappings)
- [Code Examples](#code-examples)
- [Complete Implementation](#complete-implementation)
- [Additional Control Functions](#additional-control-functions)
- [Important Notes](#important-notes)
- [Troubleshooting](#troubleshooting)

## Overview

The Unitree SDK2 provides programmatic control over robot modes that are typically accessed via remote control button combinations. The three most important control modes are:

1. **Damping Mode** (L1+A on remote)
2. **Locked Standing** (L1+UP on remote) 
3. **Operation Control** (R2+X on remote)

## Remote Control Button Mappings

### 1. Damping Mode (L1+A)
- **Purpose**: Safe mode that allows the robot to be moved manually with reduced resistance
- **SDK Function**: `sport_client.Damp()`
- **FSM ID**: `1`
- **Use Case**: Manual positioning, emergency stop, safe handling

### 2. Locked Standing (L1+UP)
- **Purpose**: Robot stands up and locks joints in position
- **SDK Function**: `sport_client.StandUp()`
- **FSM ID**: `1004`
- **Use Case**: Stable standing position, preparation for movement

### 3. Operation Control (R2+X)
- **Purpose**: Active control mode for movement and body adjustments
- **SDK Function**: `sport_client.BalanceStand()`
- **FSM ID**: `1002`
- **Use Case**: Walking, body orientation control, dynamic movements

## Code Examples

### Basic Setup

```cpp
#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>

// Initialize DDS communication
unitree::robot::ChannelFactory::Instance()->Init(0, "your_network_interface");

// Create and initialize sport client
unitree::robot::go2::SportClient sport_client;
sport_client.SetTimeout(10.0f);
sport_client.Init();
```

### 1. Damping Mode (L1+A Equivalent)

```cpp
void enterDampingMode() {
    std::cout << "Entering Damping Mode (L1+A equivalent)" << std::endl;
    int32_t result = sport_client.Damp();
    
    if (result == 0) {
        std::cout << "Successfully entered damping mode" << std::endl;
        // Robot is now in low-resistance mode for manual handling
    } else {
        std::cout << "Failed to enter damping mode, error: " << result << std::endl;
    }
}
```

### 2. Locked Standing (L1+UP Equivalent)

```cpp
void enterLockedStanding() {
    std::cout << "Entering Locked Standing (L1+UP equivalent)" << std::endl;
    int32_t result = sport_client.StandUp();
    
    if (result == 0) {
        std::cout << "Successfully entered locked standing mode" << std::endl;
        // Robot is now standing with joints locked
    } else {
        std::cout << "Failed to enter locked standing mode, error: " << result << std::endl;
    }
}
```

### 3. Operation Control (R2+X Equivalent)

```cpp
void enterOperationControl() {
    std::cout << "Entering Operation Control (R2+X equivalent)" << std::endl;
    int32_t result = sport_client.BalanceStand();
    
    if (result == 0) {
        std::cout << "Successfully entered operation control mode" << std::endl;
        std::cout << "Robot is ready for movement commands" << std::endl;
    } else {
        std::cout << "Failed to enter operation control mode, error: " << result << std::endl;
    }
}
```

### Movement Commands (Operation Control Mode)

```cpp
// Basic movement (vx: forward/back, vy: left/right, vyaw: rotation)
void moveRobot(float vx, float vy, float vyaw) {
    int32_t result = sport_client.Move(vx, vy, vyaw);
    if (result == 0) {
        std::cout << "Movement command sent successfully" << std::endl;
    } else {
        std::cout << "Failed to send movement command, error: " << result << std::endl;
    }
}

// Body orientation control
void setBodyOrientation(float roll, float pitch, float yaw) {
    int32_t result = sport_client.Euler(roll, pitch, yaw);
    if (result == 0) {
        std::cout << "Body orientation set successfully" << std::endl;
    }
}

// Body height control (range: -0.18 to 0.03)
void setBodyHeight(float height) {
    int32_t result = sport_client.BodyHeight(height);
    if (result == 0) {
        std::cout << "Body height set successfully" << std::endl;
    }
}

// Stop all movement
void stopMovement() {
    sport_client.StopMove();
    std::cout << "Movement stopped" << std::endl;
}
```

## Complete Implementation

Here's a complete example class that implements all three control modes:

```cpp
#include <iostream>
#include <unistd.h>  // for sleep()
#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>

class RobotController {
public:
    RobotController() {
        sport_client.SetTimeout(10.0f);
        sport_client.Init();
        std::cout << "Robot controller initialized" << std::endl;
    }
    
    // Damping mode - equivalent to L1+A on remote
    bool enterDampingMode() {
        std::cout << "Entering Damping Mode (L1+A equivalent)" << std::endl;
        int32_t result = sport_client.Damp();
        
        if (result == 0) {
            std::cout << "✓ Successfully entered damping mode" << std::endl;
            std::cout << "  Robot joints are now compliant for manual handling" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to enter damping mode, error: " << result << std::endl;
            return false;
        }
    }
    
    // Locked standing - equivalent to L1+UP on remote
    bool enterLockedStanding() {
        std::cout << "Entering Locked Standing (L1+UP equivalent)" << std::endl;
        int32_t result = sport_client.StandUp();
        
        if (result == 0) {
            std::cout << "✓ Successfully entered locked standing mode" << std::endl;
            std::cout << "  Robot is standing with joints locked in position" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to enter locked standing mode, error: " << result << std::endl;
            return false;
        }
    }
    
    // Operation control - equivalent to R2+X on remote
    bool enterOperationControl() {
        std::cout << "Entering Operation Control (R2+X equivalent)" << std::endl;
        int32_t result = sport_client.BalanceStand();
        
        if (result == 0) {
            std::cout << "✓ Successfully entered operation control mode" << std::endl;
            std::cout << "  Robot is ready for movement and control commands" << std::endl;
            std::cout << "  Available commands:" << std::endl;
            std::cout << "    - moveRobot(vx, vy, vyaw)" << std::endl;
            std::cout << "    - setBodyOrientation(roll, pitch, yaw)" << std::endl;
            std::cout << "    - setBodyHeight(height)" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to enter operation control mode, error: " << result << std::endl;
            return false;
        }
    }
    
    // Movement control (use after entering operation control mode)
    bool moveRobot(float vx, float vy, float vyaw) {
        std::cout << "Moving robot: vx=" << vx << ", vy=" << vy << ", vyaw=" << vyaw << std::endl;
        int32_t result = sport_client.Move(vx, vy, vyaw);
        
        if (result == 0) {
            std::cout << "✓ Movement command sent successfully" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to send movement command, error: " << result << std::endl;
            return false;
        }
    }
    
    // Body orientation control
    bool setBodyOrientation(float roll, float pitch, float yaw) {
        std::cout << "Setting body orientation: roll=" << roll << ", pitch=" << pitch << ", yaw=" << yaw << std::endl;
        int32_t result = sport_client.Euler(roll, pitch, yaw);
        
        if (result == 0) {
            std::cout << "✓ Body orientation set successfully" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to set body orientation, error: " << result << std::endl;
            return false;
        }
    }
    
    // Body height control
    bool setBodyHeight(float height) {
        std::cout << "Setting body height: " << height << std::endl;
        int32_t result = sport_client.BodyHeight(height);
        
        if (result == 0) {
            std::cout << "✓ Body height set successfully" << std::endl;
            return true;
        } else {
            std::cout << "✗ Failed to set body height, error: " << result << std::endl;
            return false;
        }
    }
    
    // Emergency stop
    void emergencyStop() {
        std::cout << "EMERGENCY STOP - Entering damping mode" << std::endl;
        sport_client.Damp();
    }
    
    // Stop movement
    void stopMovement() {
        sport_client.StopMove();
        std::cout << "Movement stopped" << std::endl;
    }
    
    // Recovery functions
    bool recoveryStand() {
        std::cout << "Executing recovery stand" << std::endl;
        int32_t result = sport_client.RecoveryStand();
        return (result == 0);
    }
    
    bool lieDown() {
        std::cout << "Robot lying down" << std::endl;
        int32_t result = sport_client.StandDown();
        return (result == 0);
    }

private:
    unitree::robot::go2::SportClient sport_client;
};

// Example usage
int main(int argc, char** argv) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <network_interface>" << std::endl;
        std::cout << "Example: " << argv[0] << " enp2s0" << std::endl;
        return -1;
    }
    
    // Initialize DDS communication
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    
    // Create robot controller
    RobotController controller;
    
    std::cout << "\n=== Robot Control Demo ===" << std::endl;
    
    // Demo sequence
    std::cout << "\n1. Starting with damping mode..." << std::endl;
    controller.enterDampingMode();
    sleep(3);
    
    std::cout << "\n2. Moving to locked standing..." << std::endl;
    controller.enterLockedStanding();
    sleep(3);
    
    std::cout << "\n3. Entering operation control mode..." << std::endl;
    controller.enterOperationControl();
    sleep(2);
    
    std::cout << "\n4. Testing movement commands..." << std::endl;
    
    // Move forward
    std::cout << "\nMoving forward..." << std::endl;
    controller.moveRobot(0.3, 0.0, 0.0);
    sleep(2);
    controller.stopMovement();
    
    // Move backward
    std::cout << "\nMoving backward..." << std::endl;
    controller.moveRobot(-0.3, 0.0, 0.0);
    sleep(2);
    controller.stopMovement();
    
    // Rotate left
    std::cout << "\nRotating left..." << std::endl;
    controller.moveRobot(0.0, 0.0, 0.5);
    sleep(2);
    controller.stopMovement();
    
    // Test body controls
    std::cout << "\n5. Testing body controls..." << std::endl;
    controller.setBodyHeight(0.05);  // Raise body
    sleep(2);
    controller.setBodyHeight(-0.05); // Lower body
    sleep(2);
    controller.setBodyHeight(0.0);   // Return to normal
    
    // Body orientation
    controller.setBodyOrientation(0.1, 0.0, 0.0);  // Roll right
    sleep(2);
    controller.setBodyOrientation(0.0, 0.1, 0.0);  // Pitch forward
    sleep(2);
    controller.setBodyOrientation(0.0, 0.0, 0.0);  // Return to level
    
    std::cout << "\n6. Demo complete. Entering damping mode for safety..." << std::endl;
    controller.enterDampingMode();
    
    std::cout << "\nDemo finished successfully!" << std::endl;
    return 0;
}
```

## Additional Control Functions

The SDK provides many additional functions for comprehensive robot control:

### Recovery and Safety Functions
```cpp
sport_client.RecoveryStand();   // Recovery stand from fallen position
sport_client.StandDown();       // Lie down safely
sport_client.StopMove();        // Stop all movement immediately
```

### Posture and Gesture Functions
```cpp
sport_client.Sit();             // Sit down
sport_client.RiseSit();         // Rise from sitting position
sport_client.Hello();           // Wave gesture (if supported)
sport_client.Stretch();         // Stretch gesture (if supported)
```

### Advanced Movement Functions
```cpp
sport_client.SpeedLevel(level); // Set speed level (0-3)
                                // 0: Slow, 1: Medium, 2: Fast, 3: Very Fast

// Continuous movement (will continue until stopped)
sport_client.Move(vx, vy, vyaw); // Call repeatedly for continuous motion

// One-time movement (moves for ~1 second then stops)
sport_client.Move(vx, vy, vyaw); // Call once for timed movement
```

### Gait and Walking Mode Functions
```cpp
// For robots that support different gaits
sport_client.StaticWalk();      // Static walking gait
sport_client.TrotRun();         // Trot running gait
sport_client.EconomicGait();    // Energy-efficient gait
```

## Important Notes

### 1. Network Configuration
- Ensure you specify the correct network interface when initializing DDS
- Common interfaces: `eth0`, `enp2s0`, `wlan0`
- Use `ip addr` or `ifconfig` to find your network interface

### 2. Error Handling
- Always check return values from SDK functions
- Return value `0` indicates success
- Negative values indicate specific error codes
- Implement proper error handling in production code

### 3. Timing and Transitions
- Allow sufficient time between mode transitions (2-3 seconds recommended)
- Some commands may take time to execute completely
- Use `sleep()` or proper synchronization between commands

### 4. Safety Considerations
- Always have an emergency stop mechanism (`Damp()` mode)
- Test in a safe environment with adequate space
- Monitor robot behavior during operation
- Be prepared to manually intervene if necessary

### 5. Robot Model Compatibility
- This documentation is primarily for GO2 robots
- Some functions may vary between robot models (B2, H1, G1)
- Check your specific robot's capabilities

### 6. Movement Parameters
- **vx**: Forward/backward velocity (-1.0 to 1.0)
- **vy**: Left/right velocity (-1.0 to 1.0)  
- **vyaw**: Rotational velocity (-1.0 to 1.0)
- **Body height**: Range typically -0.18 to 0.03 meters
- **Euler angles**: Roll, pitch, yaw in radians

## Troubleshooting

### Common Issues and Solutions

1. **Connection Failed**
   ```
   Error: Failed to initialize sport client
   Solution: Check network interface name and robot connectivity
   ```

2. **Command Not Responding**
   ```
   Error: Robot not responding to commands
   Solution: Ensure robot is in the correct mode and powered on
   ```

3. **Movement Commands Ignored**
   ```
   Error: Move commands have no effect
   Solution: Enter operation control mode first using BalanceStand()
   ```

4. **Timeout Errors**
   ```
   Error: Command timeout
   Solution: Increase timeout value or check network stability
   ```

### Debug Commands
```cpp
// Check current robot state
// Subscribe to robot state messages for debugging
unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_> subscriber("rt/sportmodestate");
```

### Compilation
```bash
# Build the example
mkdir build && cd build
cmake ..
make

# Run with network interface
./your_program eth0  # Replace eth0 with your interface
```

## Conclusion

This documentation provides comprehensive control over Unitree robots using the SDK2, offering programmatic equivalents to all major remote control functions. The three primary modes (Damping, Locked Standing, and Operation Control) form the foundation for safe and effective robot operation.

For additional information and advanced features, refer to the [Unitree Document Center](https://support.unitree.com/home/zh/developer).

