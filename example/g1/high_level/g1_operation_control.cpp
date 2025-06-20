#include <iostream>
#include <thread>
#include <chrono>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

int main(int argc, char const *argv[]) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <network_interface>" << std::endl;
        std::cout << "Example: " << argv[0] << " eth0" << std::endl;
        return -1;
    }
    
    // Initialize DDS communication
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    
    // Create and initialize client
    unitree::robot::g1::LocoClient client;
    client.SetTimeout(10.0f);
    client.Init();
    
    std::cout << "Entering operation control mode (R2+X equivalent)..." << std::endl;
    
    // Enter operation control mode
    int32_t result = client.BalanceStand();
    
    if (result != 0) {
        std::cout << "✗ Failed to enter operation control mode, error: " << result << std::endl;
        return -1;
    }
    
    std::cout << "✓ Operation control mode activated - robot ready for movement" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // Demonstrate basic movements
    std::cout << "Moving forward..." << std::endl;
    client.SetVelocity(0.3, 0.0, 0.0, 1.0);  // vx, vy, omega, duration
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    std::cout << "Moving backward..." << std::endl;
    client.SetVelocity(-0.3, 0.0, 0.0, 1.0);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    std::cout << "Rotating left..." << std::endl;
    client.SetVelocity(0.0, 0.0, 0.5, 1.0);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    std::cout << "Stopping movement..." << std::endl;
    client.StopMove();
    
    std::cout << "✓ Movement demo complete" << std::endl;
    
    return 0;
}

