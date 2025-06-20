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
    client.SetTimeout(30.0f);  // Longer timeout for diagnosis
    client.Init();
    
    std::cout << "G1 Robot Status Check" << std::endl;
    std::cout << "Network interface: " << argv[1] << std::endl;
    std::cout << "Timeout: 30 seconds" << std::endl;
    std::cout << "========================" << std::endl;
    
    // Check FSM ID
    std::cout << "1. Checking FSM ID..." << std::endl;
    int fsm_id;
    int32_t result = client.GetFsmId(fsm_id);
    if (result == 0) {
        std::cout << "✓ Current FSM ID: " << fsm_id << std::endl;
        switch(fsm_id) {
            case 1: std::cout << "  Status: Damping mode" << std::endl; break;
            case 1002: std::cout << "  Status: Balance stand mode" << std::endl; break;
            case 1004: std::cout << "  Status: Locked standing mode" << std::endl; break;
            default: std::cout << "  Status: Unknown mode (" << fsm_id << ")" << std::endl; break;
        }
    } else {
        std::cout << "✗ Failed to get FSM ID, error: " << result << std::endl;
        if (result == 3104) {
            std::cout << "  This is a timeout error - robot may not be responding" << std::endl;
            std::cout << "  Check: Robot power, network connection, DDS communication" << std::endl;
        }
        return -1;
    }
    
    // Check FSM Mode
    std::cout << "\n2. Checking FSM Mode..." << std::endl;
    int fsm_mode;
    result = client.GetFsmMode(fsm_mode);
    if (result == 0) {
        std::cout << "✓ Current FSM Mode: " << fsm_mode << std::endl;
    } else {
        std::cout << "✗ Failed to get FSM Mode, error: " << result << std::endl;
    }
    
    // Check Balance Mode
    std::cout << "\n3. Checking Balance Mode..." << std::endl;
    int balance_mode;
    result = client.GetBalanceMode(balance_mode);
    if (result == 0) {
        std::cout << "✓ Current Balance Mode: " << balance_mode << std::endl;
    } else {
        std::cout << "✗ Failed to get Balance Mode, error: " << result << std::endl;
    }
    
    std::cout << "\n========================" << std::endl;
    std::cout << "Status check complete." << std::endl;
    
    if (fsm_id == 1) {
        std::cout << "\nNote: Robot is in damping mode." << std::endl;
        std::cout << "You may need to manually position the robot before trying to stand." << std::endl;
    }
    
    return 0;
}

