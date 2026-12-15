
#pragma once
//
// Created by gaeta on 2024-06-20.
//

#ifndef FPVUE_PRINT_UTIL_H
#define FPVUE_PRINT_UTIL_H


#include <time.h>
#include <stdlib.h>
#include <stdint.h>
#include <iomanip>


inline  void printHexData(const uint8_t* data, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        // Print each byte in hex, with 2 digits and leading zeros
        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]) << " ";
    }
    std::cout << std::dec << std::endl;  // Switch back to decimal formatting
}

#endif //FPVUE_PRINT_UTIL_H