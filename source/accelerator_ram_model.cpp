#include "accelerator_ram_model.h"
#include <stdexcept>

AcceleratorRAMModel::AcceleratorRAMModel(uint64_t size_bytes) :
    ram_(size_bytes), // Initialize vector with zeros
    total_size_(size_bytes) {
    std::cout << "Accelerator RAM initialized with " << total_size_ << " bytes." << std::endl;
}

uint8_t AcceleratorRAMModel::read_byte(uint64_t address) {
    if (address >= total_size_) {
        throw std::out_of_range("Read address out of bounds");
    }
    return ram_[address];
    // --- Extension Point: Detailed DRAM Timing of Read ---
    // Introduce read latencies on DRAM operations:
    // - RAS and CAS latency
    // - Row Precharge Time
    // - Refresh cycles
    // - Bank conflicts
    // This function would likely return data after a certain number of cycles --
    // integrate this into the MemoryController's cycle mechanism.
}

void AcceleratorRAMModel::write_byte(uint64_t address, uint8_t value) {
    if (address >= total_size_) {
        throw std::out_of_range("Write address out of bounds");
    }
    ram_[address] = value;
    // --- Extension Point: Detailed DRAM Timing (Write) ---
    // Introduce write latencies.
    // Consider write buffer behavior.
}

uint64_t AcceleratorRAMModel::get_total_size() const {
    return total_size_;
}

double AcceleratorRAMModel::get_bandwidth(uint32_t effective_stride_bytes) const {
    if (effective_stride_bytes == 0) {
        // A stride of 0 is invalid for bandwidth calculation; return 0.
        return 0.0;
    }

    // Bandwidth in bytes/cycle depends inversely on the read stride.
    return MAX_BANDWIDTH_AT_STRIDE_1_BYTES_PER_CYCLE / effective_stride_bytes;

    // --- Extension Point: More Realistic Bandwidth Modeling ---
    // The current model is a simple inverse relationship based on stride.
    // A more realistic model would consider:
    // - Bus width (e.g., 64-bit, 128-bit bus means 8 or 16 bytes per transfer)
    // - DRAM clock frequency
    // - Number of memory channels
    // - Burst lengths
    // - Open vs. closed page policies
    // - Bank parallelism
    // - Bank conflict
}