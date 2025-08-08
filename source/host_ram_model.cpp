#include "host_ram_model.h"

HostRAMModel::HostRAMModel(uint64_t size_bytes) : ram_size_bytes_(size_bytes) {
    ram_data_.resize(ram_size_bytes_, 0); // Initialize with zeros
    std::cout << "Host RAM Model initialized with " << ram_size_bytes_ << " bytes." << std::endl;
}

uint8_t HostRAMModel::read_byte(uint64_t address) {
    if (address >= ram_size_bytes_) {
        throw std::out_of_range("Host RAM read address out of bounds: " + std::to_string(address));
    }
    return ram_data_[address];
}

void HostRAMModel::write_byte(uint64_t address, uint8_t data) {
    if (address >= ram_size_bytes_) {
        throw std::out_of_range("Host RAM write address out of bounds: " + std::to_string(address));
    }
    ram_data_[address] = data;
}