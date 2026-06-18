#include <iostream>
#include <soem/ethercat.h>

char IOmap[4096];

int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <ifname>\n";
        return 1;
    }

    if (ec_init(argv[1]) <= 0) {
        std::cerr << "No socket connection on " << argv[1] << "\n";
        return 1;
    }

    if (ec_config_init(FALSE) <= 0) {
        std::cerr << "No slaves found!\n";
        return 1;
    }

    ec_config_map(&IOmap);

    for (int i = 1; i <= ec_slavecount; i++) {
        std::cout << "Slave " << i << ":\n";
        std::cout << "  Ibytes: " << ec_slave[i].Ibytes << " bits: " << ec_slave[i].Ibits << "\n";
        std::cout << "  Obytes: " << ec_slave[i].Obytes << " bits: " << ec_slave[i].Obits << "\n";
    }

    ec_close();
    return 0;
}
