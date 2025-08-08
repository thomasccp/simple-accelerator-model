#ifndef ACCELERATOR_RAM_MODEL_H
#define ACCELERATOR_RAM_MODEL_H

#include "common.h"
#include "config.h"
#include <vector>
#include <iostream>

class AcceleratorRAMModel {
public:
    // Constructor: Initialize RAM with a certain size
    AcceleratorRAMModel(uint64_t size_bytes);

    // Read a single byte from memory
    uint8_t read_byte(uint64_t address);

    // Write a single byte to memory
    void write_byte(uint64_t address, uint8_t value);

    // Simulate bandwidth calculation based on stride 
    double get_bandwidth(uint32_t effective_stride_bytes) const;

    uint64_t get_total_size() const;

private:
    std::vector<uint8_t> ram_;
    uint64_t total_size_;
};

#endif