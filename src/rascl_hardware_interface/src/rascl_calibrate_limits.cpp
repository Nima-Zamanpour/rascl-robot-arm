#include <iostream>
#include <fstream>
#include <vector>
#include <chrono>
#include <thread>
#include <cmath>

#include <soem/soem.h>

// Constants for encoder scaling
std::vector<double> counts_per_rev_ = {3211264.0, 3211264.0, 3211264.0, 3876.0};
char IOmap[4096];
ecx_contextt ecx_context;

void write_controlword(uint16_t slave, uint16_t value) {
    int os = sizeof(value);
    ecx_SDOwrite(&ecx_context, slave, 0x6040, 0, FALSE, os, &value, EC_TIMEOUTRXM);
}

uint16_t read_statusword(uint16_t slave) {
    uint16_t value = 0;
    int os = sizeof(value);
    ecx_SDOread(&ecx_context, slave, 0x6041, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
    return value;
}

uint32_t read_digital_inputs(uint16_t slave) {
    uint32_t value = 0;
    int os = sizeof(value);
    ecx_SDOread(&ecx_context, slave, 0x60FD, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
    return value;
}

int32_t read_actual_position(uint16_t slave) {
    int32_t value = 0;
    int os = sizeof(value);
    ecx_SDOread(&ecx_context, slave, 0x6064, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
    return value;
}

void write_target_velocity(uint16_t slave, int32_t velocity) {
    int os = sizeof(velocity);
    ecx_SDOwrite(&ecx_context, slave, 0x60FF, 0, FALSE, os, &velocity, EC_TIMEOUTRXM);
}

void write_target_position(uint16_t slave, int32_t position) {
    int os = sizeof(position);
    ecx_SDOwrite(&ecx_context, slave, 0x607A, 0, FALSE, os, &position, EC_TIMEOUTRXM);
}

void set_mode(uint16_t slave, int8_t mode) {
    int os = sizeof(mode);
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, os, &mode, EC_TIMEOUTRXM);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <ifname>\n";
        return 1;
    }

    if (ecx_init(&ecx_context, argv[1]) <= 0) {
        std::cerr << "No socket connection on " << argv[1] << "\n";
        return 1;
    }

    if (ecx_config_init(&ecx_context) <= 0) {
        std::cerr << "No slaves found!\n";
        return 1;
    }

    ecx_config_map_group(&ecx_context, IOmap, 0);
    ecx_configdc(&ecx_context);

    std::cout << "Found " << ecx_context.slavecount << " slaves.\n";

    // Request OP state
    ecx_statecheck(&ecx_context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
    for (int i = 1; i <= ecx_context.slavecount; i++) {
        ecx_context.slavelist[i].state = EC_STATE_OPERATIONAL;
    }
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    ecx_writestate(&ecx_context, 0);
    ecx_statecheck(&ecx_context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);

    std::vector<double> min_limits(ecx_context.slavecount, -10000.0);
    std::vector<double> max_limits(ecx_context.slavecount, 10000.0);

    for (int slave = 1; slave <= 3; ++slave) {
        std::cout << "\n========================================\n";
        std::cout << "Calibrating Slave " << slave << "...\n";

        // Enable drive
        write_controlword(slave, 0x0080); // Fault reset
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        write_controlword(slave, 0x0006); // Shutdown
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        write_controlword(slave, 0x0007); // Switch on
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        write_controlword(slave, 0x000F); // Enable operation
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // 1. Home to Middle Sensor
        std::cout << "Homing to middle sensor...\n";
        set_mode(slave, 6);
        write_controlword(slave, 0x001F);
        while (!(read_statusword(slave) & 0x1000)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        write_controlword(slave, 0x000F);
        std::cout << "Homed! Current physical position is exactly 0.0.\n";

        // 2. Find Negative Limit
        std::cout << "Searching for Negative Limit Switch (Mode 1)...\n";
        set_mode(slave, 1); // Profile Position Mode
        write_target_position(slave, -100000000); // Huge negative target
        write_controlword(slave, 0x003F); // Trigger absolute movement
        
        while (true) {
            ecx_send_processdata(&ecx_context);
            ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

            uint32_t inputs = read_digital_inputs(slave);
            if (inputs & 0x0001) { // Hit Negative Limit!
                write_controlword(slave, 0x010F); // Halt! (Bit 8)
                break;
            }
            uint16_t sw = read_statusword(slave);
            if (sw & 0x0008) {
                std::cout << "Drive FAULTED! (Hit hard stop?)\n";
                write_controlword(slave, 0x0080); // Reset
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Let it settle
        int32_t min_raw = read_actual_position(slave);
        min_limits[slave-1] = (min_raw / counts_per_rev_[slave-1]) * 2.0 * M_PI;
        std::cout << "Negative Limit Found: " << min_limits[slave-1] << " rad\n";

        // 3. Return to 0.0 safely
        std::cout << "Returning to center...\n";
        set_mode(slave, 1); // Profile Position
        write_target_position(slave, 0);
        write_controlword(slave, 0x003F); // Start absolute positioning
        while (std::abs(read_actual_position(slave)) > 1000) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        write_controlword(slave, 0x000F);

        // 4. Find Positive Limit
        std::cout << "Searching for Positive Limit Switch (Mode 1)...\n";
        set_mode(slave, 1); // Profile Position Mode
        write_target_position(slave, 100000000); // Huge positive target
        write_controlword(slave, 0x003F); // Trigger absolute movement
        
        while (true) {
            ecx_send_processdata(&ecx_context);
            ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

            uint32_t inputs = read_digital_inputs(slave);
            if (inputs & 0x0002) { // Hit Positive Limit!
                write_controlword(slave, 0x010F); // Halt! (Bit 8)
                break;
            }
            uint16_t sw = read_statusword(slave);
            if (sw & 0x0008) {
                std::cout << "Drive FAULTED! (Hit hard stop?)\n";
                write_controlword(slave, 0x0080); // Reset
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Let it settle
        int32_t max_raw = read_actual_position(slave);
        max_limits[slave-1] = (max_raw / counts_per_rev_[slave-1]) * 2.0 * M_PI;
        std::cout << "Positive Limit Found: " << max_limits[slave-1] << " rad\n";

        // 5. Return to 0.0 safely
        std::cout << "Returning to center...\n";
        set_mode(slave, 1); // Profile Position
        write_target_position(slave, 0);
        write_controlword(slave, 0x003F);
        while (std::abs(read_actual_position(slave)) > 1000) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        write_controlword(slave, 0x000F);
    }

    // Write to rascl_calibration.txt
    std::ofstream out("rascl_calibration.txt");
    for(int i=0; i<3; ++i) {
        out << min_limits[i] << " " << max_limits[i] << "\n";
    }
    out.close();

    std::cout << "\nCalibration Complete! Saved to rascl_calibration.txt\n";
    return 0;
}
