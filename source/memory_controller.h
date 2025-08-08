#ifndef MEMORY_CONTROLLER_H
#define MEMORY_CONTROLLER_H

#include "Common.h"
#include "accelerator_ram_model.h"
#include "host_ram_model.h"
#include <queue>
#include <map>
#include <set>
#include <list>
#include <iostream>
#include <vector>

class MemoryController {
public:
    MemoryController(AcceleratorRAMModel* ram_model, HostRAMModel* host_ram_model, uint32_t num_cores, size_t driver_rb_capacity = 16);

    void submit_core_request(const std::vector<MemoryRequest>& requests);
    void submit_driver_message(const DriverMessage& message);
    void cycle();
    void print_performance_summary() const;

private:
    AcceleratorRAMModel* accelerator_ram_;
    HostRAMModel* host_ram_;
    uint32_t num_cores_;
    uint64_t current_cycle_;
    uint64_t next_request_id_;

    std::map<uint32_t, std::queue<MemoryRequest>> core_request_queues_;
    
    std::vector<DriverMessage> driver_message_ring_buffer_;
    size_t driver_rb_head_idx_;
    size_t driver_rb_tail_idx_;
    size_t driver_rb_capacity_;

    std::map<uint64_t, uint64_t> allocated_memory_blocks_;
    uint64_t next_allocation_address_;

    uint32_t current_arbitration_core_id_;

    struct InFlightCoreRequest {
        MemoryRequest original_request;
        uint64_t start_cycle;
        uint64_t cycles_remaining;
        uint64_t bytes_transferred_this_cycle;
        uint64_t total_bytes_to_transfer;
        uint32_t effective_stride_for_bandwidth;
    };
    std::list<InFlightCoreRequest> in_flight_core_requests_;

    struct InFlightH2DTransfer {
        DriverMessage original_message; // Store the original message for data/addresses
        uint64_t start_cycle;
        uint64_t cycles_remaining;
        uint64_t bytes_transferred_so_far; // Track partial transfer progress
        uint64_t total_bytes_to_transfer;
    };
    std::list<InFlightH2DTransfer> in_flight_h2d_transfers_;

    struct InFlightD2HTransfer {
        DriverMessage original_message; // Store the original message for data/addresses
        uint64_t start_cycle;
        uint64_t cycles_remaining;
        uint64_t bytes_transferred_so_far; // Track partial transfer progress
        uint64_t total_bytes_to_transfer;
    };
    std::list<InFlightD2HTransfer> in_flight_d2h_transfers_;

    void update_in_flight_requests();
    
    void arbitration_logic();

    void core_data_movement(MemoryRequest& request);

    void process_driver_message(const DriverMessage& message);
    
    bool is_address_allocated(uint64_t address, uint64_t size) const;

    uint32_t get_optimized_stride(const MemoryRequest& request) const;

    std::vector<uint8_t> read_data_element(uint64_t address, DataWidthBytes data_width_bytes);
    void write_data_element(uint64_t address, DataWidthBytes data_width_bytes, const std::vector<uint8_t>& data_bytes);

    std::vector<uint8_t> read_data_element_bit(uint64_t byte_address, uint8_t bit_offset);
    void write_data_element_bit(uint64_t byte_address, uint8_t bit_offset, uint8_t value_to_write);

    uint64_t allocate_memory(uint64_t size);
    void deallocate_memory(uint64_t address);

    uint64_t total_core_requests_completed_;
    uint64_t total_core_request_latency_cycles_;
    uint64_t total_bytes_transferred_core_;
    
    uint64_t total_h2d_bytes_transferred_;
    uint64_t total_d2h_bytes_transferred_;
    uint64_t total_h2d_transfer_latency_cycles_;
    uint64_t total_d2h_transfer_latency_cycles_;
    uint64_t total_h2d_transfers_completed_;
    uint64_t total_d2h_transfers_completed_;

    std::map<DataWidthBytes, uint64_t> total_bytes_transferred_core_per_datawidth_;
    std::map<DataWidthBytes, uint64_t> total_cycles_spent_per_datawidth_; 
};

#endif