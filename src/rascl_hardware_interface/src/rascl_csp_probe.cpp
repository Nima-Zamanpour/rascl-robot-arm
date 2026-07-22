#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

#include <soem/soem.h>

namespace
{
char io_map[4096];
ecx_contextt context;

void write_u16(uint8_t *buffer, uint16_t value)
{
  buffer[0] = static_cast<uint8_t>(value & 0xffU);
  buffer[1] = static_cast<uint8_t>((value >> 8U) & 0xffU);
}

void write_i32(uint8_t *buffer, int32_t value)
{
  const uint32_t bits = static_cast<uint32_t>(value);
  buffer[0] = static_cast<uint8_t>(bits & 0xffU);
  buffer[1] = static_cast<uint8_t>((bits >> 8U) & 0xffU);
  buffer[2] = static_cast<uint8_t>((bits >> 16U) & 0xffU);
  buffer[3] = static_cast<uint8_t>((bits >> 24U) & 0xffU);
}

int32_t read_i32(const uint8_t *buffer)
{
  const uint32_t bits =
    static_cast<uint32_t>(buffer[0]) |
    (static_cast<uint32_t>(buffer[1]) << 8U) |
    (static_cast<uint32_t>(buffer[2]) << 16U) |
    (static_cast<uint32_t>(buffer[3]) << 24U);
  return static_cast<int32_t>(bits);
}

bool sdo_write(uint16_t slave, uint16_t index, uint8_t subindex, int size, void *value)
{
  return ecx_SDOwrite(
    &context, slave, index, subindex, FALSE, size, value, EC_TIMEOUTRXM) > 0;
}

bool sdo_read(uint16_t slave, uint16_t index, uint8_t subindex, int size, void *value)
{
  int actual_size = size;
  return ecx_SDOread(
    &context, slave, index, subindex, FALSE, &actual_size, value, EC_TIMEOUTRXM) > 0;
}

bool enable_csp(uint16_t slave)
{
  uint16_t controlword = 0x0080;
  if (!sdo_write(slave, 0x6040, 0, sizeof(controlword), &controlword)) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  controlword = 0x0006;
  if (!sdo_write(slave, 0x6040, 0, sizeof(controlword), &controlword)) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  int8_t mode = 8;
  if (!sdo_write(slave, 0x6060, 0, sizeof(mode), &mode)) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  uint8_t displayed_mode = 0;
  if (!sdo_read(slave, 0x6061, 0, sizeof(displayed_mode), &displayed_mode) || displayed_mode != 8) {
    std::cerr << "Slave " << slave << " did not report CSP mode, display="
              << static_cast<int>(displayed_mode) << "\n";
    return false;
  }

  controlword = 0x0007;
  if (!sdo_write(slave, 0x6040, 0, sizeof(controlword), &controlword)) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  controlword = 0x000f;
  if (!sdo_write(slave, 0x6040, 0, sizeof(controlword), &controlword)) return false;
  return true;
}

}  // namespace

int main(int argc, char **argv)
{
  if (argc < 2 || argc > 4) {
    std::cerr << "Usage: " << argv[0] << " <ifname> [slave=1] [delta_counts=10000]\n";
    return 1;
  }

  const int slave = argc >= 3 ? std::atoi(argv[2]) : 1;
  const int32_t delta = argc >= 4 ? static_cast<int32_t>(std::atoi(argv[3])) : 10000;
  if (slave < 1 || slave > 4 || delta == 0 || std::abs(delta) > 30000) {
    std::cerr << "slave must be 1..4 and delta_counts must be between -30000 and 30000, excluding zero\n";
    return 1;
  }

  if (ecx_init(&context, argv[1]) <= 0 || ecx_config_init(&context) < 4) {
    std::cerr << "Could not initialize EtherCAT or find four slaves\n";
    return 1;
  }
  ecx_config_map_group(&context, io_map, 0);
  ecx_configdc(&context);
  if (ecx_statecheck(&context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_SAFE_OP) {
    std::cerr << "EtherCAT did not reach safe-operational state\n";
    ecx_close(&context);
    return 1;
  }
  for (int index = 1; index <= context.slavecount; ++index) {
    context.slavelist[index].state = EC_STATE_OPERATIONAL;
  }
  bool operational = false;
  context.slavelist[0].state = EC_STATE_OPERATIONAL;
  for (int attempt = 0; attempt < 100 && !operational; ++attempt) {
    ecx_send_processdata(&context);
    ecx_receive_processdata(&context, EC_TIMEOUTRET);
    for (int index = 1; index <= context.slavecount; ++index) {
      ecx_writestate(&context, index);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ecx_readstate(&context);
    operational = true;
    for (int index = 1; index <= context.slavecount; ++index) {
      operational = operational &&
        context.slavelist[index].state == EC_STATE_OPERATIONAL;
    }
  }
  if (!operational) {
    std::cerr << "EtherCAT did not reach operational state\n";
    ecx_readstate(&context);
    for (int index = 1; index <= context.slavecount; ++index) {
      std::cerr << "slave " << index << " state=0x"
                << std::hex << context.slavelist[index].state
                << " AL=0x" << context.slavelist[index].ALstatuscode
                << std::dec << "\n";
    }
    ecx_close(&context);
    return 1;
  }

  std::vector<int32_t> start(context.slavecount + 1, 0);
  for (int index = 1; index <= context.slavecount; ++index) {
    if (!sdo_read(index, 0x6064, 0, sizeof(int32_t), &start[index])) {
      std::cerr << "Could not read actual position from slave " << index << "\n";
      ecx_close(&context);
      return 1;
    }
    if (!enable_csp(static_cast<uint16_t>(index))) {
      std::cerr << "Could not enable CSP on slave " << index << "\n";
      ecx_close(&context);
      return 1;
    }
  }

  std::cout << "Slave " << slave << " start=" << start[slave]
            << " target=" << start[slave] + delta << " counts\n";
  for (int cycle = 0; cycle < 500; ++cycle) {
    for (int index = 1; index <= context.slavecount; ++index) {
      uint8_t *outputs = context.slavelist[index].outputs;
      if (outputs == nullptr) {
        std::cerr << "Slave " << index << " has no RxPDO buffer\n";
        ecx_close(&context);
        return 1;
      }
      const int32_t target = index == slave ? start[index] + delta : start[index];
      write_u16(outputs, 0x000f);
      write_i32(outputs + 2, target);
    }
    ecx_send_processdata(&context);
    const int wkc = ecx_receive_processdata(&context, EC_TIMEOUTRET);
    if (cycle % 50 == 0) {
      const uint8_t *inputs = context.slavelist[slave].inputs;
      if (inputs == nullptr) {
        std::cerr << "Slave " << slave << " has no TxPDO buffer\n";
        ecx_close(&context);
        return 1;
      }
      const uint16_t status = static_cast<uint16_t>(inputs[0]) |
        static_cast<uint16_t>(inputs[1]) << 8U;
      std::cout << "cycle=" << cycle << " WKC=" << wkc
                << " status=0x" << std::hex << status << std::dec
                << " actual=" << read_i32(inputs + 4) << "\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  std::cout << "Returning slave " << slave << " to start position\n";
  for (int cycle = 0; cycle < 500; ++cycle) {
    for (int index = 1; index <= context.slavecount; ++index) {
      uint8_t *outputs = context.slavelist[index].outputs;
      if (outputs == nullptr) {
        std::cerr << "Slave " << index << " has no RxPDO buffer during return\n";
        ecx_close(&context);
        return 1;
      }
      write_u16(outputs, 0x000f);
      write_i32(outputs + 2, start[index]);
    }
    ecx_send_processdata(&context);
    ecx_receive_processdata(&context, EC_TIMEOUTRET);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  for (int cycle = 0; cycle < 10; ++cycle) {
    for (int index = 1; index <= context.slavecount; ++index) {
      uint8_t *outputs = context.slavelist[index].outputs;
      if (outputs != nullptr) {
        write_u16(outputs, 0x0006);
        write_i32(outputs + 2, start[index]);
      }
    }
    ecx_send_processdata(&context);
    ecx_receive_processdata(&context, EC_TIMEOUTRET);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ecx_close(&context);
  return 0;
}
