#ifndef CONFIG_H
#define CONFIG_H

#include <cstdint>
#include <cstddef>

const uint64_t RAM_SIZE = 1024 * 1024; // Total size of Accelerator RAM in bytes
const uint32_t NUM_CORES = 2;          // Number of cores
const size_t DRIVER_RB_CAPACITY = 4;   // Capacity of the Driver Message Ring Buffer

const double MAX_BANDWIDTH_AT_STRIDE_1_BYTES_PER_CYCLE = 16.0; // Max achievable bandwidth in bytes/cycle for contiguous access

const uint64_t SIMULATION_TOTAL_CYCLES = 500; // Total cycles to run the simulation

const uint64_t HOST_RAM_BASE_ADDRESS = 0x0; // Base address for host memory operations

#endif