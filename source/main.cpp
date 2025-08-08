#include "host_ram_model.h"
#include "accelerator_ram_model.h"
#include "memory_controller.h"
#include <iostream>
#include <vector>
#include <random>

std::vector<uint8_t> create_data(size_t num_bytes) {
    std::vector<uint8_t> data(num_bytes);
    std::iota(data.begin(), data.end(), 0); // Fill with 0, 1, 2, ...
    return data;
}

std::vector<uint8_t> create_random_data(size_t num_bytes) {
    std::vector<uint8_t> data(num_bytes);
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(0, 255);
    for (size_t i = 0; i < num_bytes; ++i) {
        data[i] = static_cast<uint8_t>(dis(gen));
    }
    return data;
}

int main() {
    std::cout << "Starting Memory Controller Simulation" << std::endl;

    // 1. Setup (parameters are defined in config.h)
    AcceleratorRAMModel accel_ram(RAM_SIZE);
    HostRAMModel host_ram(RAM_SIZE);
    MemoryController mem_controller(&accel_ram, &host_ram, NUM_CORES, DRIVER_RB_CAPACITY);

    uint64_t current_accel_addr_offset = 0;
    uint64_t allocated_host_addr = HOST_RAM_BASE_ADDRESS;

    // 2. Allocate memory in Accelerator RAM
    DriverMessage alloc_msg = {ALLOCATE_MEMORY, 0, 0, 256, {}}; // Allocate 256 bytes for basic tests
    mem_controller.submit_driver_message(alloc_msg);
    mem_controller.cycle(); 
    current_accel_addr_offset += 256;
    // For simplcity, the address is manually tracked in this testbench rather than retrieving from a driver response.
    // A more robust testbench would simulate driver responses to get allocated addresses.

    // Scenario 1a: H2D Transfer
    std::cout << "\n--- Scenario 1a: Host to Device Transfer ---" << std::endl;
    uint64_t h2d_dest_addr = current_accel_addr_offset; // Destination in Accelerator RAM
    uint64_t h2d_size = 64; // 64 bytes
    std::vector<uint8_t> h2d_data = create_random_data(h2d_size);

    // Manually allocate this range in Accelerator RAM for H2D transfer
    DriverMessage alloc_h2d_target_msg = {ALLOCATE_MEMORY, 0, 0, h2d_size, {}};
    mem_controller.submit_driver_message(alloc_h2d_target_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Ensure allocation goes through
    current_accel_addr_offset += h2d_size;

    DriverMessage h2d_msg = {H2D_TRANSFER, allocated_host_addr, h2d_dest_addr, h2d_size, h2d_data};
    mem_controller.submit_driver_message(h2d_msg);

    std::cout << "Running cycles for H2D transfer..." << std::endl;
    for (int i = 0; i < 20; ++i) { // Enough cycles for 64 bytes at 16 bytes/cycle (4 cycles)
        mem_controller.cycle();
    }

    // Scenario 1b: D2H Transfer
    std::cout << "\n--- Scenario 1b: Device to Host Transfer ---" << std::endl;
    uint64_t d2h_source_addr = h2d_dest_addr; // Use the data written by H2D
    uint64_t d2h_size = h2d_size; // Same size
    uint64_t d2h_dest_addr = allocated_host_addr + 0x100; // Destination in Host RAM

    DriverMessage d2h_msg = {D2H_TRANSFER, d2h_source_addr, d2h_dest_addr, d2h_size, {}};
    mem_controller.submit_driver_message(d2h_msg);

    // Run cycles to complete D2H transfer
    std::cout << "Running cycles for D2H transfer..." << std::endl;
    for (int i = 0; i < 20; ++i) { // Enough cycles
        mem_controller.cycle();
    }

    // Scenario 2: Simple Core Load/Store (WORD datawidth)
    std::cout << "\n--- Scenario 2: Simple Core Load/Store (WORD) ---" << std::endl;
    uint64_t core_test_addr = current_accel_addr_offset; // Address in Accelerator RAM
    uint32_t word_data = 0xAABBCCDD;
    std::vector<uint8_t> word_data_bytes = {
        static_cast<uint8_t>((word_data >> 0) & 0xFF),
        static_cast<uint8_t>((word_data >> 8) & 0xFF),
        static_cast<uint8_t>((word_data >> 16) & 0xFF),
        static_cast<uint8_t>((word_data >> 24) & 0xFF)
    };

    // Manually allocate this range in Accelerator RAM
    DriverMessage alloc_core_target_msg = {ALLOCATE_MEMORY, 0, 0, WORD*8, {}}; // Allocate 32 bytes
    mem_controller.submit_driver_message(alloc_core_target_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Ensure allocation goes through
    current_accel_addr_offset += WORD*8;

    // Core 0 writes a WORD
    std::vector<MemoryRequest> reqs_word_write;
    reqs_word_write.push_back({
        0, // core_id
        core_test_addr, // address
        WORD, // datawidth
        8,    // element_count
        WORD, // stride
        MEM_REQ_STORE, // type: STORE
        word_data_bytes,
        0, 0, {} // request_id, submission_cycle, requests (empty for single)
    });
    mem_controller.submit_core_request(reqs_word_write);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Run cycles for write

    // Core 0 reads a WORD
    std::vector<MemoryRequest> reqs_word_read;
    reqs_word_read.push_back({
        0, // core_id
        core_test_addr, // address
        WORD, // datawidth
        8,    // element_count
        WORD, // stride
        MEM_REQ_LOAD, // type: LOAD
        {},   // data (empty for read)
        0, 0, {} // request_id, submission_cycle, requests (empty for single)
    });
    mem_controller.submit_core_request(reqs_word_read);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Run cycles for read

    // Scenario 3: Simple Core Load/Store Strided
    std::cout << "\n--- Scenario 3: Simple Core Load/Store Strided ---" << std::endl;

    // Manually allocate this range in Accelerator RAM
    DriverMessage alloc_core_strided_target_msg = {ALLOCATE_MEMORY, 0, 0, WORD*16, {}}; // Allocate 64 bytes
    mem_controller.submit_driver_message(alloc_core_strided_target_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Ensure allocation goes through
    current_accel_addr_offset += WORD*16;
    // Core 0 writes a WORD
    std::vector<MemoryRequest> reqs_word_write_strided;
    reqs_word_write_strided.push_back({
        0, // core_id
        core_test_addr, // address
        WORD, // datawidth
        8,    // element_count
        WORD*2, // stride
        MEM_REQ_STORE, // type: STORE
        word_data_bytes,
        0, 0, {} // request_id, submission_cycle, requests (empty for single)
    });
    mem_controller.submit_core_request(reqs_word_write_strided);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Run cycles for write

    // Core 0 reads a WORD
    std::vector<MemoryRequest> reqs_word_read_strided;
    reqs_word_read_strided.push_back({
        0, // core_id
        core_test_addr, // address
        WORD, // datawidth
        8,    // element_count
        WORD*2, // stride
        MEM_REQ_LOAD, // type: LOAD
        {},   // data (empty for read)
        0, 0, {} // request_id, submission_cycle, requests (empty for single)
    });
    mem_controller.submit_core_request(reqs_word_read_strided);
    for (int i = 0; i < 5; ++i) mem_controller.cycle(); // Run cycles for read

    // Scenario 4: Demonstrating Block/Matrix Request Optimization
    std::cout << "\n--- Scenario 4: Demonstrating Block/Matrix Request Optimization ---" << std::endl;
    uint64_t matrix_base_addr = current_accel_addr_offset; // Start address for matrix in Accelerator RAM
    uint32_t matrix_rows = 4;
    uint32_t matrix_cols = 4;
    uint32_t element_size_bytes = WORD; // Each element is a WORD (4 bytes)
    uint32_t matrix_pitch_bytes = matrix_cols * element_size_bytes; // Pitch if rows are contiguous
    uint32_t total_matrix_bytes = matrix_rows * matrix_pitch_bytes;

    // Manually allocate space for the matrix
    DriverMessage alloc_matrix_msg = {ALLOCATE_MEMORY, 0, 0, total_matrix_bytes, {}};
    mem_controller.submit_driver_message(alloc_matrix_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle();

    std::vector<MemoryRequest> individual_matrix_writes;
    std::vector<uint8_t> all_matrix_data;
    // Populate requests to write a 4x4 matrix of WORDs, row by row
    for (uint32_t c = 0; c < matrix_cols; ++c) {
        for (uint32_t r = 0; r < matrix_rows; ++r) {
            uint64_t current_element_addr = matrix_base_addr + (r * matrix_pitch_bytes) + (c * element_size_bytes);
            std::vector<uint8_t> element_data = create_data(element_size_bytes); // Unique data for each element
            all_matrix_data.insert(all_matrix_data.end(), element_data.begin(), element_data.end());
            
            individual_matrix_writes.push_back({
                0, // core_id
                current_element_addr, // address
                WORD, // datawidth
                1,    // element_count
                WORD, // stride
                MEM_REQ_STORE, // type: STORE
                element_data,
                0, 0, {} // request_id, submission_cycle, requests (empty for single)
            });
        }
    }
    
    std::cout << "\nCore 0 Submitting 4x4 Matrix Write (16 individual WORD writes, will be optimized into a block)..." << std::endl;
    mem_controller.submit_core_request(individual_matrix_writes);
    for (int i = 0; i < 20; ++i) mem_controller.cycle(); // Run enough cycles for matrix write

    // Read the matrix back using an optimized block read
    std::cout << "\nCore 0 Submitting 4x4 Matrix Read (16 individual WORD reads, will be optimized into a block)..." << std::endl;
    std::vector<MemoryRequest> individual_matrix_reads;
    for (uint32_t r = 0; r < matrix_rows; ++r) {
        for (uint32_t c = 0; c < matrix_cols; ++c) {
            uint64_t current_element_addr = matrix_base_addr + (r * matrix_pitch_bytes) + (c * element_size_bytes);
            individual_matrix_reads.push_back({
                0, // core_id
                current_element_addr, // address
                WORD, // datawidth
                1,    // element_count
                WORD, // stride
                MEM_REQ_LOAD, // type: LOAD
                {},   // data (empty for read)
                0, 0, {} // request_id, submission_cycle, requests (empty for single)
            });
        }
    }
    mem_controller.submit_core_request(individual_matrix_reads);
    for (int i = 0; i < 20; ++i) mem_controller.cycle(); // Run enough cycles for matrix read

    // --- Scenario 5: Demonstrating Round-Robin Arbitration Impact ---
    std::cout << "\n--- Scenario 5: Demonstrating Round-Robin Arbitration Impact ---\n" << std::endl;

    // Allocate distinct memory regions for Core 0 and Core 1 via DriverMessages
    uint64_t core0_rr_base_addr = current_accel_addr_offset; // Base address for Core 0 in RR test
    uint64_t rr_alloc_size = 256; // 256 bytes per core

    std::cout << "Allocating " << rr_alloc_size << " bytes for Core 0 round-robin test via DriverMessage..." << std::endl;
    DriverMessage alloc_core0_rr_msg = {ALLOCATE_MEMORY, 0, 0, rr_alloc_size, {}};
    mem_controller.submit_driver_message(alloc_core0_rr_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle();
    current_accel_addr_offset += rr_alloc_size;


    uint64_t core1_rr_base_addr = current_accel_addr_offset; // Base address for Core 1 in RR test
    std::cout << "Allocating " << rr_alloc_size << " bytes for Core 1 round-robin test via DriverMessage..." << std::endl;
    DriverMessage alloc_core1_rr_msg = {ALLOCATE_MEMORY, 0, 0, rr_alloc_size, {}};
    mem_controller.submit_driver_message(alloc_core1_rr_msg);
    for (int i = 0; i < 5; ++i) mem_controller.cycle();
    current_accel_addr_offset += rr_alloc_size;


    std::cout << "Core 0 allocated round-robin test memory at 0x" << std::hex << core0_rr_base_addr << std::dec << std::endl;
    std::cout << "Core 1 allocated round-robin test memory at 0x" << std::hex << core1_rr_base_addr << std::dec << std::endl;


    // Core 0 submits 3 medium-sized write requests
    std::cout << "\nCore 0 Submitting 3 Write Requests (each 16 bytes)..." << std::endl;
    for (int i = 0; i < 3; ++i) {
        std::vector<uint8_t> data_to_write = create_random_data(16); // 16 bytes of data
        std::vector<MemoryRequest> core0_reqs;
        core0_reqs.push_back({
            0, // core_id
            core0_rr_base_addr + (i * 16), // address
            BYTE, // datawidth
            16,   // element_count
            1,    // stride
            MEM_REQ_STORE, // type: STORE
            data_to_write,
            0, 0, {} // request_id, submission_cycle, requests (empty for single)
        });
        mem_controller.submit_core_request(core0_reqs);
    }

    // Core 1 submits 3 medium-sized write requests (immediately after Core 0's submissions)
    std::cout << "Core 1 Submitting 3 Write Requests (each 16 bytes)..." << std::endl;
    for (int i = 0; i < 3; ++i) {
        std::vector<uint8_t> data_to_write = create_random_data(16); // 16 bytes of data
        std::vector<MemoryRequest> core1_reqs;
        core1_reqs.push_back({
            1, // core_id
            core1_rr_base_addr + (i * 16), // address
            BYTE, // datawidth
            16,   // element_count
            1,    // stride
            MEM_REQ_STORE, // type: STORE
            data_to_write,
            0, 0, {} // request_id, submission_cycle, requests (empty for single)
        });
        mem_controller.submit_core_request(core1_reqs);
    }

    // Round-robin -- requests from Core 0 and Core 1 are selected and processed in an interleaved manner.
    std::cout << "\nRunning cycles to process concurrent requests. Observe logs for interleaving..." << std::endl;
    for (int i = 0; i < 50; ++i) { // Run enough cycles to complete 6 requests
        mem_controller.cycle();
    }

    std::cout << "\n--- End Round-Robin Arbitration Scenario ---\n" << std::endl;

    // Final performance summary
    mem_controller.print_performance_summary();

    std::cout << "\nSimulation Finished." << std::endl;

    return 0;
}