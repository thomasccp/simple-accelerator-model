#include "memory_controller.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <iomanip>

MemoryController::MemoryController(AcceleratorRAMModel* ram_model, HostRAMModel* host_ram_model, uint32_t num_cores, size_t driver_rb_capacity)
    : accelerator_ram_(ram_model),
      host_ram_(host_ram_model),
      num_cores_(num_cores),
      current_cycle_(0),
      next_request_id_(0),
      next_allocation_address_(0),
      current_arbitration_core_id_(0),
      driver_message_ring_buffer_(driver_rb_capacity),
      driver_rb_head_idx_(0),
      driver_rb_tail_idx_(0),
      driver_rb_capacity_(driver_rb_capacity),
      total_core_requests_completed_(0),
      total_core_request_latency_cycles_(0),
      total_bytes_transferred_core_(0),
      total_h2d_bytes_transferred_(0),
      total_d2h_bytes_transferred_(0),
      total_h2d_transfer_latency_cycles_(0), 
      total_d2h_transfer_latency_cycles_(0), 
      total_h2d_transfers_completed_(0),     
      total_d2h_transfers_completed_(0) {     

    for (uint32_t i = 0; i < num_cores_; ++i) {
        core_request_queues_[i] = std::queue<MemoryRequest>();
    }

    total_bytes_transferred_core_per_datawidth_[BIT] = 0;
    total_bytes_transferred_core_per_datawidth_[BYTE] = 0;
    total_bytes_transferred_core_per_datawidth_[HALF_WORD] = 0;
    total_bytes_transferred_core_per_datawidth_[WORD] = 0;
    total_bytes_transferred_core_per_datawidth_[DOUBLE_WORD] = 0;

    total_cycles_spent_per_datawidth_[BIT] = 0;
    total_cycles_spent_per_datawidth_[BYTE] = 0;
    total_cycles_spent_per_datawidth_[HALF_WORD] = 0;
    total_cycles_spent_per_datawidth_[WORD] = 0;
    total_cycles_spent_per_datawidth_[DOUBLE_WORD] = 0;

    std::cout << "Memory Controller initialized for " << num_cores_ << " cores with Driver Ring Buffer Capacity: " << driver_rb_capacity_ << std::endl;
}

// Core interface for cores to submit memory requests.
void MemoryController::submit_core_request(const std::vector<MemoryRequest>& requests) {
    if (requests.empty()) {
        std::cout << "Submitted empty list of requests from core. Skipping." << std::endl;
        return;
    }
    
    // Determine the type of the first request to infer overall vector type
    MemoryRequestType base_type = requests[0].type;
    uint32_t core_id = requests[0].core_id;

    // If requests.size() > 1 and the first request is a simple LOAD/STORE,
    // it's a this is a list of individual loads/stores that can be optimized into a block.
    if (requests.size() > 1 && (base_type == MEM_REQ_LOAD || base_type == MEM_REQ_STORE)) {
        // Identify min/max address to determine the total span of the block.
        uint64_t min_addr = (uint64_t)-1;
        uint64_t max_addr = 0;

        for (const auto& sub_req : requests) {
            uint32_t sub_req_datawidth_bytes = (sub_req.datawidth == BIT) ? 1 : static_cast<uint32_t>(sub_req.datawidth);
            uint64_t sub_req_end_addr = sub_req.address + (static_cast<uint64_t>(sub_req.element_count) - 1) * sub_req.stride + sub_req_datawidth_bytes - 1;
            
            if (sub_req.address < min_addr) {
                min_addr = sub_req.address;
            }
            if (sub_req_end_addr > max_addr) {
                max_addr = sub_req_end_addr;
            }
        }

        uint64_t total_span_bytes = (max_addr - min_addr) + 1;

        // Dynamically rewrite the requests for block access: Create a single optimized request.
        MemoryRequest optimized_block_request;
        optimized_block_request.core_id = core_id;
        optimized_block_request.request_id = next_request_id_++;
        optimized_block_request.submission_cycle = current_cycle_;
        
        // Set type to MEM_REQ_VECTOR_LOAD/STORE to signify this is an optimized block request.
        optimized_block_request.type = (base_type == MEM_REQ_LOAD) ? MEM_REQ_VECTOR_LOAD : MEM_REQ_VECTOR_STORE;
        
        optimized_block_request.address = min_addr;        // Start address of the contiguous block
        optimized_block_request.datawidth = BYTE;           // Access in bytes for contiguous transfer
        optimized_block_request.element_count = total_span_bytes; // Total bytes in the block
        optimized_block_request.stride = 1;                 // Contiguous access

        // Store the original individual requests within this new block request
        optimized_block_request.requests = requests; 

        core_request_queues_[core_id].push(optimized_block_request);
        std::cout << "Core " << core_id << " submitted an **OPTIMIZED BLOCK ACCESS** (ID " << optimized_block_request.request_id;
        std::cout << ", " << total_span_bytes << " bytes @ " << optimized_block_request.address << ") from " << requests.size() << " individual requests." << std::endl;

    } else {
        // If it's a single request, or already a MEM_REQ_VECTOR_LOAD/STORE type
        MemoryRequest single_request = requests[0]; // Take the first request
        single_request.request_id = next_request_id_++;
        single_request.submission_cycle = current_cycle_;
        core_request_queues_[core_id].push(single_request);
        std::cout << "Core " << core_id << " submitted single Request ID " << single_request.request_id;
        std::cout << " (Type: " << single_request.type << ", Addr: " << single_request.address << ", DW: " << static_cast<int>(single_request.datawidth);
        std::cout << " , Elements: " << single_request.element_count << ", Stride: " << single_request.stride << ")." << std::endl;
    }

    // --- Extension Point: More Robust Block/Matrix Optimization ---
    // The current implementation assumes contiguous requests will be optimized, it can be extended:
    // - Explicitly detect contiguous blocks: Instead of relying on individual requests,
    //   implement a pre-processing step here that analyzes a batch of requests
    //   to identify contiguous memory regions that can be merged into a single block transfer request.
    // - Handle non-aligned blocks: If requests are block-like but not perfectly
    //   aligned to bus widths, the optimization logic might need to handle padding or partial transfers.
}

// Interface for the host driver to send messages (e.g., allocation, H2D/D2H transfers).
void MemoryController::submit_driver_message(const DriverMessage& message) {
    if (((driver_rb_head_idx_ + 1) % driver_rb_capacity_) == driver_rb_tail_idx_) {
        std::cerr << "[Cycle " << current_cycle_ << "] ERROR: Driver ring buffer is full. Message dropped." << std::endl;
        return;

        // -- Extension Point: Handshaking 
        // Model explicit, low-level handshaking signals (e.g. ready/valid) at cycle-accurate level.
    }

    driver_message_ring_buffer_[driver_rb_head_idx_] = message;
    driver_rb_head_idx_ = (driver_rb_head_idx_ + 1) % driver_rb_capacity_;
    std::cout << "[Cycle " << current_cycle_ << "] Driver submitted a message (Type: " << message.type << ") to ring buffer. Head at: " << driver_rb_head_idx_ << std::endl;
}

// Advances the simulation by one cycle, updating in-flight requests and performing arbitration.
void MemoryController::cycle() {
    current_cycle_++;
    update_in_flight_requests();
    arbitration_logic();
}

// Manages the lifecycle of core, H2D, and D2H transfers that are currently consuming cycles.
// Perform actual data movement of core, H2D, D2H, transfers
void MemoryController::update_in_flight_requests() {
    // Update In-Flight Core Transfers
    auto it_core = in_flight_core_requests_.begin();
    while (it_core != in_flight_core_requests_.end()) {
        if (it_core->cycles_remaining > 0) {
            it_core->cycles_remaining--;

            // For now, the whole request is consuming cycles and completing at the end
            // A more detailed model would transfer bytes each cycle based on bandwidth
            if (it_core->cycles_remaining == 0) {
                std::cout << "[Cycle " << current_cycle_ << "] Core Request ID " << it_core->original_request.request_id
                          << " from Core " << it_core->original_request.core_id << " completed." << std::endl;

                total_bytes_transferred_core_per_datawidth_[it_core->original_request.datawidth] += it_core->total_bytes_to_transfer;
                core_data_movement(it_core->original_request); // Perform actual data movement of core

                total_core_requests_completed_++;
                total_core_request_latency_cycles_ += (current_cycle_ - it_core->original_request.submission_cycle);
                total_bytes_transferred_core_ += it_core->total_bytes_to_transfer;

                it_core = in_flight_core_requests_.erase(it_core);
            } else {
                ++it_core;
            }
        } else {
            it_core = in_flight_core_requests_.erase(it_core);
        }
    }

    // Update In-Flight H2D Transfers
    auto it_h2d = in_flight_h2d_transfers_.begin();
    while (it_h2d != in_flight_h2d_transfers_.end()) {
        if (it_h2d->cycles_remaining > 0) {
            it_h2d->cycles_remaining--;

            double effective_bandwidth = accelerator_ram_->get_bandwidth(1); // Bytes per cycle
            uint64_t bytes_this_cycle = static_cast<uint64_t>(effective_bandwidth);
            
            // Ensure we don't transfer more than total_bytes_to_transfer
            uint64_t bytes_to_copy_this_cycle = std::min(bytes_this_cycle, it_h2d->total_bytes_to_transfer - it_h2d->bytes_transferred_so_far);

            // Perform actual byte-by-byte transfer of H2D for this cycle
            for (uint64_t i = 0; i < bytes_to_copy_this_cycle; ++i) {
                uint64_t current_host_addr = it_h2d->original_message.source_address + it_h2d->bytes_transferred_so_far + i;
                uint64_t current_accel_addr = it_h2d->original_message.destination_address + it_h2d->bytes_transferred_so_far + i;
                try {
                    uint8_t byte_data = it_h2d->original_message.data[it_h2d->bytes_transferred_so_far + i];
                    accelerator_ram_->write_byte(current_accel_addr, byte_data);
                } catch (const std::out_of_range& e) {
                    std::cerr << "  ERROR during H2D transfer data access (byte " << (it_h2d->bytes_transferred_so_far + i) << "): " << e.what() << std::endl;
                    // Stop transfer on error
                    it_h2d->cycles_remaining = 0; 
                    break;
                }
            }
            it_h2d->bytes_transferred_so_far += bytes_to_copy_this_cycle;

            if (it_h2d->cycles_remaining == 0) {
                std::cout << "[Cycle " << current_cycle_ << "] H2D Transfer completed. Total bytes: " << it_h2d->total_bytes_to_transfer << std::endl;
                total_h2d_bytes_transferred_ += it_h2d->total_bytes_to_transfer;
                total_h2d_transfers_completed_++;
                total_h2d_transfer_latency_cycles_ += (current_cycle_ - it_h2d->start_cycle);
                it_h2d = in_flight_h2d_transfers_.erase(it_h2d);
            } else {
                ++it_h2d;
            }
        } else {
            it_h2d = in_flight_h2d_transfers_.erase(it_h2d);
        }
    }

    // Update In-Flight D2H Transfers
    auto it_d2h = in_flight_d2h_transfers_.begin();
    while (it_d2h != in_flight_d2h_transfers_.end()) {
        if (it_d2h->cycles_remaining > 0) {
            it_d2h->cycles_remaining--;

            double effective_bandwidth = accelerator_ram_->get_bandwidth(1); // Bytes per cycle
            uint64_t bytes_this_cycle = static_cast<uint64_t>(effective_bandwidth);

            uint64_t bytes_to_copy_this_cycle = std::min(bytes_this_cycle, it_d2h->total_bytes_to_transfer - it_d2h->bytes_transferred_so_far);

            // Perform actual byte-by-byte transfer of D2H for this cycle
            for (uint64_t i = 0; i < bytes_to_copy_this_cycle; ++i) {
                uint64_t current_accel_addr = it_d2h->original_message.source_address + it_d2h->bytes_transferred_so_far + i;
                uint64_t current_host_addr = it_d2h->original_message.destination_address + it_d2h->bytes_transferred_so_far + i;
                try {
                    uint8_t byte_data = accelerator_ram_->read_byte(current_accel_addr);
                    host_ram_->write_byte(current_host_addr, byte_data);
                } catch (const std::out_of_range& e) {
                    std::cerr << "  ERROR during D2H transfer data access (byte " << (it_d2h->bytes_transferred_so_far + i) << "): " << e.what() << std::endl;
                    // Stop transfer on error
                    it_d2h->cycles_remaining = 0;
                    break;
                }
            }
            it_d2h->bytes_transferred_so_far += bytes_to_copy_this_cycle;

            if (it_d2h->cycles_remaining == 0) {
                std::cout << "[Cycle " << current_cycle_ << "] D2H Transfer completed. Total bytes: " << it_d2h->total_bytes_to_transfer << std::endl;
                total_d2h_bytes_transferred_ += it_d2h->total_bytes_to_transfer;
                total_d2h_transfers_completed_++;
                total_d2h_transfer_latency_cycles_ += (current_cycle_ - it_d2h->start_cycle);
                it_d2h = in_flight_d2h_transfers_.erase(it_d2h);
            } else {
                ++it_d2h;
            }
        } else {
            it_d2h = in_flight_d2h_transfers_.erase(it_d2h);
        }
    }

    // --- Extension Point: Integrate DRAM Latencies ---
    // When a request is 'in-flight' (being serviced), its remaining_cycles_to_complete_ is decremented.
    // In a detailed DRAM model, instead of simply decrementing by 1 each cycle,
    // the model could account for the actual cycle cost of specific DRAM operations (e.g. row activate, column read/write, precharge).
    // For example
    // for (auto it = in_flight_core_requests_.begin(); it != in_flight_core_requests_.end(); ) {
    //     uint64_t cycles_consumed = accelerator_ram_->simulate_access(*it);
    //     it->cycles_remaining -= cycles_consumed;
    // }
}

// Implements the priority and round-robin arbitration for requests.
void MemoryController::arbitration_logic() {
    // 1. Prioritize Driver Messages from ring buffer
    if (driver_rb_head_idx_ != driver_rb_tail_idx_) {
        DriverMessage message_to_process = driver_message_ring_buffer_[driver_rb_tail_idx_];
        driver_rb_tail_idx_ = (driver_rb_tail_idx_ + 1) % driver_rb_capacity_;
        
        std::cout << "[Cycle " << current_cycle_ << "] Arbitrator selected Driver Message (Type: " << message_to_process.type << "). Tail at: " << driver_rb_tail_idx_ << std::endl;
        process_driver_message(message_to_process);
        return; // Process one driver message and then stop for this cycle to give it highest priority
    }

    // 2. Prioritize in-flight driver transfers if they are in progress
    // This assumes they are actively consuming bandwidth
    // No new core requests initiated if driver transfers are ongoing.
    if (!in_flight_h2d_transfers_.empty() || !in_flight_d2h_transfers_.empty()) {
        return;
    }

    // 3. Core Request Arbitration
    // Issue new core requests if no driver messages or in-flight driver transfers
    // Iterates through cores in a round-robin fashion starting from current_arbitration_core_id_.
    bool request_issued_this_cycle = false;
    for (uint32_t i = 0; i < num_cores_; ++i) {
        uint32_t arb_core_id = (current_arbitration_core_id_ + i) % num_cores_;

        if (!core_request_queues_[arb_core_id].empty()) {
            if (in_flight_core_requests_.empty() || in_flight_core_requests_.front().cycles_remaining == 0) {
                 MemoryRequest selected_request = core_request_queues_[arb_core_id].front();
                 core_request_queues_[arb_core_id].pop();

                 uint64_t total_bytes_for_request;
                 if (selected_request.datawidth == BIT) {
                     total_bytes_for_request = static_cast<uint64_t>(std::ceil(static_cast<double>(selected_request.element_count) / 8.0));
                     if (total_bytes_for_request == 0 && selected_request.element_count > 0) total_bytes_for_request = 1;
                 } else {
                     total_bytes_for_request = (static_cast<uint64_t>(selected_request.datawidth) * selected_request.element_count);
                 }

                 if (!is_address_allocated(selected_request.address, total_bytes_for_request)) {
                     std::cerr << "[Cycle " << current_cycle_ << "] ERROR: Core " << arb_core_id << " Request ID "
                               << selected_request.request_id << ": Memory address 0x" << std::hex << selected_request.address
                               << " (size " << std::dec << total_bytes_for_request << " bytes) is not fully allocated in Accelerator RAM. Request dropped." << std::endl;
                     continue;
                 }

                 uint32_t effective_stride_for_bandwidth = get_optimized_stride(selected_request);
                 double effective_bandwidth = accelerator_ram_->get_bandwidth(effective_stride_for_bandwidth);
                 uint64_t cycles_needed = (total_bytes_for_request > 0 && effective_bandwidth > 0) ?
                                          static_cast<uint64_t>(std::ceil(total_bytes_for_request / effective_bandwidth)) : 0;
                 if (cycles_needed == 0 && total_bytes_for_request > 0) cycles_needed = 1;

                 in_flight_core_requests_.push_back({ // Push to in_flight_core_requests_
                     selected_request,
                     current_cycle_,
                     cycles_needed,
                     0,
                     total_bytes_for_request,
                     effective_stride_for_bandwidth
                 });

                 // Accumulate cycles spent for this datawidth when the request is issued
                 total_cycles_spent_per_datawidth_[selected_request.datawidth] += cycles_needed;


                 std::cout << "[Cycle " << current_cycle_ << "] Arbitrator selected core request ID "
                           << selected_request.request_id << " from Core " << arb_core_id
                           << ". Bytes: " << total_bytes_for_request << ", Cycles needed: " << cycles_needed
                           << ", Effective Bandwidth: " << effective_bandwidth << " bytes/cycle." << std::endl;

                 current_arbitration_core_id_ = (arb_core_id + 1) % num_cores_;
                 request_issued_this_cycle = true;
                 break;
            }
        }
    }

    // --- Extension Point: More Complex Arbitration ---
    // - Priority-based: Cores with higher priority get served first.
    // - Weighted Round-Robin: Cores get a certain number of slots or a variable share of bandwidth.
    // - QoS-aware: Prioritize requests based on latency requirements or type (e.g., critical data).
    // - Age-based: Prioritize older requests.
    // - Bank/Channel-aware: Factor in which memory bank/channel the request targets to minimize conflicts or optimize access patterns.
}

// Performs the actual read/write for a completed core request.
void MemoryController::core_data_movement(MemoryRequest& request) {
    std::cout << "  Processing Core Request ID " << request.request_id << ": Addr=" << request.address
              << ", Datawidth=" << static_cast<int>(request.datawidth)
              << ", Count=" << request.element_count << ", Stride=" << request.stride << std::endl;

    if (request.type == MEM_REQ_VECTOR_LOAD || request.type == MEM_REQ_VECTOR_STORE) {
        // This is an optimized block request. Iterate through its original sub-requests for data movement.
        std::cout <<"  Handling optimized block request (ID " << request.request_id << ") with << " << request.requests.size() << " sub-requests." << std::endl;
        for (auto& sub_req : request.requests) { // Iterate over mutable sub_reqs to populate data for loads
            if (sub_req.datawidth == BIT) {
                if (sub_req.type == MEM_REQ_STORE) { // Original sub-request was a 1-bit store
                    for (uint32_t i = 0; i < sub_req.element_count; ++i) {
                        uint64_t current_byte_address = sub_req.address + ((static_cast<uint64_t>(i) / 8) * sub_req.stride);
                        uint8_t bit_offset_within_byte = i % 8;
                        if (i >= sub_req.data.size()) {
                            std::cerr << "    ERROR: Not enough data in sub-request.data for 1-bit element " << i << " during write." << std::endl;
                            break;
                        }
                        uint8_t value_to_write = sub_req.data[i];
                        write_data_element_bit(current_byte_address, bit_offset_within_byte, value_to_write);
                    }
                } else { // Original sub-request was a 1-bit load
                    sub_req.data.clear();
                    sub_req.data.reserve(sub_req.element_count);
                    for (uint32_t i = 0; i < sub_req.element_count; ++i) {
                        uint64_t current_byte_address = sub_req.address + ((static_cast<uint64_t>(i) / 8) * sub_req.stride);
                        uint8_t bit_offset_within_byte = i % 8;
                        std::vector<uint8_t> loaded_bit_data = read_data_element_bit(current_byte_address, bit_offset_within_byte);
                        if (loaded_bit_data.empty()) {
                            std::cerr << "    ERROR: Failed to read 1-bit data for element " << i << " of sub-request." << std::endl;
                            sub_req.data.clear();
                            break;
                        }
                        sub_req.data.push_back(loaded_bit_data[0]);
                    }
                }
            } else { // Non-BIT datawidth for sub-requests
                if (sub_req.type == MEM_REQ_STORE) { // Original sub-request was a multi-byte store
                    uint32_t bytes_per_element = static_cast<uint32_t>(sub_req.datawidth);
                    for (uint32_t i = 0; i < sub_req.element_count; ++i) {
                        uint64_t current_element_physical_address = sub_req.address + (static_cast<uint64_t>(i) * sub_req.stride);
                        if ((static_cast<uint64_t>(i+1) * bytes_per_element) > sub_req.data.size()) {
                            std::cerr << "    ERROR: Not enough data in sub-request.data for element " << i << " during write." << std::endl;
                            break;
                        }
                        std::vector<uint8_t> element_data_to_write(
                            sub_req.data.begin() + (static_cast<uint64_t>(i) * bytes_per_element),
                            sub_req.data.begin() + (static_cast<uint64_t>(i+1) * bytes_per_element)
                        );
                        write_data_element(current_element_physical_address, sub_req.datawidth, element_data_to_write);
                    }
                } else { // Original sub-request was a multi-byte load
                    sub_req.data.clear();
                    uint32_t bytes_per_element = static_cast<uint32_t>(sub_req.datawidth);
                    sub_req.data.reserve(sub_req.element_count * bytes_per_element);
                    for (uint32_t i = 0; i < sub_req.element_count; ++i) {
                        uint64_t current_element_physical_address = sub_req.address + (static_cast<uint64_t>(i) * sub_req.stride);
                        std::vector<uint8_t> loaded_element_data = read_data_element(current_element_physical_address, sub_req.datawidth);
                        sub_req.data.insert(sub_req.data.end(), loaded_element_data.begin(), loaded_element_data.end());
                    }
                }
            }
        }
    } else { // Handle single MEM_REQ_LOAD or MEM_REQ_STORE requests, i.e. not an optimized block request
        if (request.datawidth == BIT) {
            std::cout << "    Handling 1-bit packed access." << std::endl;
            if (request.type == MEM_REQ_STORE) {
                for (uint32_t i = 0; i < request.element_count; ++i) {
                    uint64_t current_byte_address = request.address + ((static_cast<uint64_t>(i) / 8) * request.stride);
                    uint8_t bit_offset_within_byte = i % 8;

                    if (i >= request.data.size()) {
                        std::cerr << "    ERROR: Not enough data in request.data for 1-bit element " << i << " during write. Data size: " << request.data.size() << std::endl;
                        return;
                    }
                    uint8_t value_to_write = request.data[i];
                    write_data_element_bit(current_byte_address, bit_offset_within_byte, value_to_write);
                }
            } else {
                request.data.clear();
                request.data.reserve(request.element_count);

                for (uint32_t i = 0; i < request.element_count; ++i) {
                    uint64_t current_byte_address = request.address + ((static_cast<uint64_t>(i) / 8) * request.stride);
                    uint8_t bit_offset_within_byte = i % 8;

                    std::vector<uint8_t> loaded_bit_data = read_data_element_bit(current_byte_address, bit_offset_within_byte);
                    if (loaded_bit_data.empty()) {
                        std::cerr << "    ERROR: Failed to read 1-bit data for element " << i << " at byte addr " << current_byte_address << ", bit offset " << static_cast<int>(bit_offset_within_byte) << std::endl;
                        request.data.clear();
                        return;
                    }
                    request.data.push_back(loaded_bit_data[0]);
                }
            }
        } else {
            if (request.type == MEM_REQ_STORE) {
                for (uint32_t i = 0; i < request.element_count; ++i) {
                    uint64_t current_element_physical_address = request.address + (static_cast<uint64_t>(i) * request.stride);
                    
                    std::vector<uint8_t> element_data_to_write(
                        request.data.begin() + (static_cast<uint64_t>(i) * request.datawidth),
                        request.data.begin() + (static_cast<uint64_t>(i+1) * request.datawidth)
                    );
                    write_data_element(current_element_physical_address, request.datawidth, element_data_to_write);
                }
            } else { // Load request
                request.data.clear();
                request.data.reserve(request.element_count * request.datawidth);

                for (uint32_t i = 0; i < request.element_count; ++i) {
                    uint64_t current_element_physical_address = request.address + (static_cast<uint64_t>(i) * request.stride);
                    std::vector<uint8_t> loaded_element_data = read_data_element(current_element_physical_address, request.datawidth);
                    request.data.insert(request.data.end(), loaded_element_data.begin(), loaded_element_data.end());
                }
            }
        }
    }
}

// Allocates/deallocate memory and issues D2H/H2D data transfers.
void MemoryController::process_driver_message(const DriverMessage& message) {
    switch (message.type) {
        case ALLOCATE_MEMORY: {
            uint64_t allocated_addr = allocate_memory(message.size);
            std::cout << "[Cycle " << current_cycle_ << "] Driver: Allocated " << message.size
                      << " bytes starting at address " << allocated_addr << std::endl;
            break;
        }
        case DEALLOCATE_MEMORY: {
            deallocate_memory(message.destination_address);
            std::cout << "[Cycle " << current_cycle_ << "] Driver: Deallocated memory at address "
                      << message.destination_address << std::endl;
            break;
        }
        case H2D_TRANSFER: {
            std::cout << "[Cycle " << current_cycle_ << "] Driver: Initiating H2D Transfer of " << message.size
                      << " bytes from Host 0x" << std::hex << message.source_address
                      << " to Device 0x" << message.destination_address << std::dec << std::endl;
            
            // Allocation check for destination in Accelerator RAM
            if (!is_address_allocated(message.destination_address, message.size)) {
                std::cerr << "  ERROR during H2D transfer initiation: Destination address 0x" << std::hex << message.destination_address
                          << std::dec << " (size " << message.size << ") is not fully allocated in Accelerator RAM. Transfer dropped." << std::endl;
                break;
            }

            double effective_bandwidth = accelerator_ram_->get_bandwidth(1); // Assume contiguous for H2D/D2H
            uint64_t cycles_needed = (message.size > 0 && effective_bandwidth > 0) ?
                                     static_cast<uint64_t>(std::ceil(message.size / effective_bandwidth)) : 0;
            if (cycles_needed == 0 && message.size > 0) cycles_needed = 1;

            in_flight_h2d_transfers_.push_back({
                message,
                current_cycle_,
                cycles_needed,
                0, // bytes_transferred_so_far
                message.size
            });
            std::cout << "  H2D transfer scheduled. Cycles needed: " << cycles_needed << std::endl;
            break;
        }
        case D2H_TRANSFER: {
            std::cout << "[Cycle " << current_cycle_ << "] Driver: Initiating D2H Transfer of " << message.size
                      << " bytes from Device 0x" << std::hex << message.source_address
                      << " to Host 0x" << message.destination_address << std::dec << std::endl;

            // Allocation check for source in Accelerator RAM
            if (!is_address_allocated(message.source_address, message.size)) {
                std::cerr << "  ERROR during D2H transfer initiation: Source address 0x" << std::hex << message.source_address
                          << std::dec << " (size " << message.size << ") is not fully allocated in Accelerator RAM. Transfer dropped." << std::endl;
                break;
            }
            
            double effective_bandwidth = accelerator_ram_->get_bandwidth(1); // Assume contiguous
            uint64_t cycles_needed = (message.size > 0 && effective_bandwidth > 0) ?
                                     static_cast<uint64_t>(std::ceil(message.size / effective_bandwidth)) : 0;
            if (cycles_needed == 0 && message.size > 0) cycles_needed = 1;

            in_flight_d2h_transfers_.push_back({
                message,
                current_cycle_,
                cycles_needed,
                0, // bytes_transferred_so_far
                message.size
            });
            std::cout << "  D2H transfer scheduled. Cycles needed: " << cycles_needed << std::endl;
            break;
        }
        default:
            std::cerr << "[Cycle " << current_cycle_ << "] Driver: Unknown message type: " << message.type << std::endl;
            break;
    }
}

// Checks if a given memory range is allocated.
bool MemoryController::is_address_allocated(uint64_t address, uint64_t size) const {
    if (size == 0) return true;

    for (const auto& pair : allocated_memory_blocks_) {
        uint64_t block_start = pair.first;
        uint64_t block_size = pair.second;
        uint64_t block_end = block_start + block_size;

        if (address < block_end && block_start < (address + size)) {
            return true;
        }
    }
    return false;
}

// Calculates the effective stride for bandwidth modeling.
uint32_t MemoryController::get_optimized_stride(const MemoryRequest& request) const {
    uint32_t actual_datawidth_bytes;
    if (request.datawidth == BIT) {
        // For 1-bit accesses, they are packed into bytes. Treat 1 byte as the fundamental unit
        actual_datawidth_bytes = 1;
    } else {
        actual_datawidth_bytes = static_cast<uint32_t>(request.datawidth);
    }

    if (actual_datawidth_bytes == 0) {
        return request.stride; // Fallback to actual stride if datawidth is somehow zero
    }

    // Effective_stride_bytes for the bandwidth calculation is (stride / datawidth)
    // Only apply if the stride is a clean multiple of the datawidth.
    if (request.stride % actual_datawidth_bytes == 0) {
        uint32_t effective_stride_for_bw = request.stride / actual_datawidth_bytes;
        // Ensure the effective stride for bandwidth is at least 1
        return std::max(1U, effective_stride_for_bw);
    } else {
        // If the stride is not a clean multiple of the datawidth,
        // use the raw request stride as the effective stride for bandwidth calculation.
        return request.stride;
    }
}

std::vector<uint8_t> MemoryController::read_data_element_bit(uint64_t byte_address, uint8_t bit_offset) {
    if (bit_offset >= 8) {
        std::cerr << "  ERROR: Invalid bit_offset " << static_cast<int>(bit_offset) << " for 1-bit read." << std::endl;
        return {};
    }
    if (!is_address_allocated(byte_address, 1)) {
        std::cerr << "  ERROR: Attempt to read 1-bit from unallocated address 0x" << std::hex << byte_address << std::dec << std::endl;
        return {};
    }
    uint8_t ram_byte = accelerator_ram_->read_byte(byte_address);
    uint8_t extracted_bit = (ram_byte >> bit_offset) & 0x01;
    return {extracted_bit};
}

void MemoryController::write_data_element_bit(uint64_t byte_address, uint8_t bit_offset, uint8_t value_to_write) {
    if (bit_offset >= 8) {
        std::cerr << "  ERROR: Invalid bit_offset " << static_cast<int>(bit_offset) << " for 1-bit write." << std::endl;
        return;
    }
    if (!is_address_allocated(byte_address, 1)) {
        std::cerr << "  ERROR: Attempt to write 1-bit to unallocated address 0x" << std::hex << byte_address << std::dec << std::endl;
        return;
    }
    uint8_t current_ram_byte = accelerator_ram_->read_byte(byte_address);
    uint8_t new_ram_byte = current_ram_byte;

    if (value_to_write & 0x01) {
        new_ram_byte |= (1 << bit_offset);
    } else {
        new_ram_byte &= ~(1 << bit_offset);
    }

    accelerator_ram_->write_byte(byte_address, new_ram_byte);
}

std::vector<uint8_t> MemoryController::read_data_element(uint64_t address, DataWidthBytes data_width_type) {
    std::vector<uint8_t> element_data_bytes;
    uint32_t bytes_to_access = static_cast<uint8_t>(data_width_type);
    element_data_bytes.reserve(bytes_to_access);

    if (!is_address_allocated(address, bytes_to_access)) {
        std::cerr << "  ERROR: Attempt to read from unallocated address range [0x" << std::hex << address
                  << ", 0x" << (address + bytes_to_access - 1) << std::dec << "]." << std::endl;
        return {};
    }

    for (uint32_t byte_idx = 0; byte_idx < bytes_to_access; ++byte_idx) {
        uint64_t current_byte_address = address + byte_idx;
        try {
            element_data_bytes.push_back(accelerator_ram_->read_byte(current_byte_address));
        } catch (const std::out_of_range& e) {
            std::cerr << "  ERROR: " << e.what() << " during multi-byte read at address " << current_byte_address << std::endl;
            return {};
        }
    }
    return element_data_bytes;
}

void MemoryController::write_data_element(uint64_t address, DataWidthBytes data_width_type, const std::vector<uint8_t>& data_bytes) {
    uint32_t bytes_to_write = static_cast<uint8_t>(data_width_type);
    if (data_bytes.size() != bytes_to_write) {
        std::cerr << "  ERROR: Data size mismatch for multi-byte write_data_element. Expected "
                  << bytes_to_write << " bytes, got " << data_bytes.size() << std::endl;
        return;
    }

    if (!is_address_allocated(address, bytes_to_write)) {
        std::cerr << "  ERROR: Attempt to write to unallocated address range [0x" << std::hex << address
                  << ", 0x" << (address + bytes_to_write - 1) << std::dec << "]." << std::endl;
        return;
    }

    for (uint32_t byte_idx = 0; byte_idx < bytes_to_write; ++byte_idx) {
        uint64_t current_byte_address = address + byte_idx;
        try {
            accelerator_ram_->write_byte(current_byte_address, data_bytes[byte_idx]);
        } catch (const std::out_of_range& e) {
            std::cerr << "  ERROR: " << e.what() << " during multi-byte write at address " << current_byte_address << std::endl;
            return;
        }
    }
}

uint64_t MemoryController::allocate_memory(uint64_t size) {
    if (next_allocation_address_ + size > accelerator_ram_->get_total_size()) {
        std::cerr << "ERROR: Memory allocation failed. Not enough RAM." << std::endl;
        return 0;
    }
    uint64_t allocated_addr = next_allocation_address_;
    allocated_memory_blocks_[allocated_addr] = size;
    next_allocation_address_ += size;
    return allocated_addr;

    // --- Extension Point: More Sophisticated Allocator ---
    // The current allocator just increments next_allocation_address_ and assigns the next available block.
    // This can lead to fragmentation if deallocated blocks are in the middle.
    // To improve:
    // - Free List Allocator: Maintain a list of free blocks. When allocating,
    //   search the free list for a block of sufficient size (First-Fit, Best-Fit, Worst-Fit).
    //   When deallocating, add the block back to the free list and potentially merge adjacent free blocks.
}

void MemoryController::deallocate_memory(uint64_t address) {
    auto it = allocated_memory_blocks_.find(address);
    if (it != allocated_memory_blocks_.end()) {
        allocated_memory_blocks_.erase(it);
    } else {
        std::cerr << "WARNING: Attempted to deallocate unallocated or invalid address: " << address << std::endl;
    }
}

void MemoryController::print_performance_summary() const {
    std::cout << "\n--- Performance Summary ---" << std::endl;
    std::cout << "Total Cycles Simulated: " << current_cycle_ << std::endl;
    std::cout << "\n--- Core Request Metrics ---" << std::endl;
    std::cout << "Total Core Requests Completed: " << total_core_requests_completed_ << std::endl;
    if (total_core_requests_completed_ > 0) {
        std::cout << "Average Core Request Latency: " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_core_request_latency_cycles_) / total_core_requests_completed_
                  << " cycles/request" << std::endl;
        std::cout << "Total Bytes Transferred for Core Requests: " << total_bytes_transferred_core_ << " bytes" << std::endl;
        std::cout << "Overall Average Throughput (Core Requests): " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_bytes_transferred_core_) / total_core_request_latency_cycles_
                  << " bytes/cycle" << std::endl;
    } else {
        std::cout << "No core requests completed." << std::endl;
    }
    std::cout << "\n--- Bytes Transferred Per Datawidth (Core Requests) ---" << std::endl;
    for (const auto& pair : total_bytes_transferred_core_per_datawidth_) {
        std::string datawidth_str;
        switch (pair.first) {
            case BIT: datawidth_str = "BIT (1-bit)"; break;
            case BYTE: datawidth_str = "BYTE (8-bit)"; break;
            case HALF_WORD: datawidth_str = "HALF_WORD (16-bit)"; break;
            case WORD: datawidth_str = "WORD (32-bit)"; break;
            case DOUBLE_WORD: datawidth_str = "DOUBLE_WORD (64-bit)"; break;
            default: datawidth_str = "UNKNOWN"; break;
        }
        std::cout << "  " << datawidth_str << ": " << pair.second << " bytes" << std::endl;
        if (total_cycles_spent_per_datawidth_.at(pair.first) > 0) { // Check for non-zero cycles
             std::cout << "    Average Bandwidth: " << std::fixed << std::setprecision(2)
                       << static_cast<double>(pair.second) / total_cycles_spent_per_datawidth_.at(pair.first) << " bytes/cycle\n" << std::endl;
        } else {
            std::cout << "    Average Bandwidth: N/A (no cycles spent for this datawidth)\n" << std::endl;
        }
    }

    std::cout << "\n--- Host to Device (H2D) Transfer Metrics ---" << std::endl;
    std::cout << "Total H2D Transfers Completed: " << total_h2d_transfers_completed_ << std::endl;
    std::cout << "Total H2D Bytes Transferred: " << total_h2d_bytes_transferred_ << " bytes" << std::endl;
    if (total_h2d_transfers_completed_ > 0) {
        std::cout << "Average H2D Transfer Latency: " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_h2d_transfer_latency_cycles_) / total_h2d_transfers_completed_
                  << " cycles/transfer" << std::endl;
    }
    if (total_h2d_transfer_latency_cycles_ > 0) {
        std::cout << "Average H2D Throughput: " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_h2d_bytes_transferred_) / total_h2d_transfer_latency_cycles_
                  << " bytes/cycle" << std::endl;
    }

    std::cout << "\n--- Device to Host (D2H) Transfer Metrics ---" << std::endl;
    std::cout << "Total D2H Transfers Completed: " << total_d2h_transfers_completed_ << std::endl;
    std::cout << "Total D2H Bytes Transferred: " << total_d2h_bytes_transferred_ << " bytes" << std::endl;
    if (total_d2h_transfers_completed_ > 0) {
        std::cout << "Average D2H Transfer Latency: " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_d2h_transfer_latency_cycles_) / total_d2h_transfers_completed_
                  << " cycles/transfer" << std::endl;
    }
    if (total_d2h_transfer_latency_cycles_ > 0) {
        std::cout << "Average D2H Throughput: " << std::fixed << std::setprecision(2)
                  << static_cast<double>(total_d2h_bytes_transferred_) / total_d2h_transfer_latency_cycles_
                  << " bytes/cycle" << std::endl;
    }
    std::cout << "-------------------------" << std::endl;
}