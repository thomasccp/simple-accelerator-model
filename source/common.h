#ifndef COMMON_H
#define COMMON_H

#include <cstdint>
#include <iostream>
#include <vector>

enum DataWidthBytes : uint8_t {
    BIT = 0,        // 1-bit data, packed 8 bits per byte
    BYTE = 1,       // 8-bit data
    HALF_WORD = 2,  // 16-bit data
    WORD = 4,       // 32-bit data
    DOUBLE_WORD = 8 // 64-bit data
};

enum DriverMessageType : uint8_t {
    ALLOCATE_MEMORY = 0,
    DEALLOCATE_MEMORY = 1,
    H2D_TRANSFER = 2, // Host to Device Transfer
    D2H_TRANSFER = 3  // Device to Host Transfer
};

enum MemoryRequestType : uint8_t {
    MEM_REQ_LOAD = 0,
    MEM_REQ_STORE = 1,
    MEM_REQ_VECTOR_LOAD = 2,  // Load request optimized from multiple individual vector loads
    MEM_REQ_VECTOR_STORE = 3  // Store request optimized from multiple individual vector stores
};

struct MemoryRequest {
    uint32_t core_id;
    uint64_t address;
    DataWidthBytes datawidth;
    uint32_t element_count;
    uint32_t stride;            // Stride in bytes
    MemoryRequestType type;
    std::vector<uint8_t> data;
    uint64_t request_id;        // Unique ID for tracking
    uint64_t submission_cycle;  // Cycle when request was submitted to controller
    std::vector<MemoryRequest> requests; // For MEM_REQ_VECTOR_LOAD/STORE, contains individual requests
};

struct DriverMessage {
    DriverMessageType type;
    uint64_t source_address;        // For H2D/D2H
    uint64_t destination_address;   // For H2D/D2H
    uint64_t size;
    std::vector<uint8_t> data;
};

inline std::ostream& operator<<(std::ostream& os, DriverMessageType type) {
    switch (type) {
        case DriverMessageType::ALLOCATE_MEMORY:
            os << "ALLOCATE_MEMORY";
            break;
        case DriverMessageType::DEALLOCATE_MEMORY:
            os << "DEALLOCATE_MEMORY";
            break;
        case DriverMessageType::H2D_TRANSFER:
            os << "H2D_TRANSFER";
            break;
        case DriverMessageType::D2H_TRANSFER:
            os << "D2H_TRANSFER";
            break;
        default:
            os << "UNKNOWN_DRIVER_MESSAGE_TYPE";
            break;
    }
    return os;
}

inline std::ostream& operator<<(std::ostream& os, MemoryRequestType type) {
    switch (type) {
        case MemoryRequestType::MEM_REQ_LOAD:
            os << "MEM_REQ_LOAD";
            break;
        case MemoryRequestType::MEM_REQ_STORE:
            os << "MEM_REQ_STORE";
            break;
        case MemoryRequestType::MEM_REQ_VECTOR_LOAD:
            os << "MEM_REQ_VECTOR_LOAD";
            break;
        case MemoryRequestType::MEM_REQ_VECTOR_STORE:
            os << "MEM_REQ_VECTOR_STORE";
            break;
        default:
            os << "UNKNOWN_MEMORY_REQUEST_TYPE";
            break;
    }
    return os;
}

#endif