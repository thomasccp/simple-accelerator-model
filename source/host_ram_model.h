#ifndef HOST_RAM_MODEL_H
#define HOST_RAM_MODEL_H

#include <vector>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

class HostRAMModel {
public:
    HostRAMModel(uint64_t size_bytes);
    ~HostRAMModel() = default;

    uint8_t read_byte(uint64_t address);
    void write_byte(uint64_t address, uint8_t data);
    uint64_t get_total_size() const { return ram_size_bytes_; }

private:
    std::vector<uint8_t> ram_data_;
    uint64_t ram_size_bytes_;
};

#endif