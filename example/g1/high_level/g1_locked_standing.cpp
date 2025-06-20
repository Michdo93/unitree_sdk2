#include <iostream>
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
    
    std::cout << "Entering locked standing mode (L1+UP equivalent)..." << std::endl;
    
    // Enter locked standing mode
    int32_t result = client.StandUp();
    
    if (result == 0) {
        std::cout << "✓ Locked standing mode activated - robot is standing with locked joints" << std::endl;
    } else {
        std::cout << "✗ Failed to enter locked standing mode, error: " << result << std::endl;
    }
    
    return 0;
}

