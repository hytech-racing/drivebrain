#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace comms {

/**
 * @brief Compress an Ouster range and reflectivity frame into a single buffer.
 * @param ranges Contiguous row-major range values, including zero-valued returns.
 * @param refl Contiguous row-major reflectivity values
 * @param width Number of columns.
 * @param height Number of rows.
 * @param output_size Receives the number of compressed bytes, or zero on failure.
 * @return Owning pointer to array [length of compressed ranges][ranges][refls], or nullptr on failure.
 */

std::unique_ptr<uint8_t[]> compressOusterImage(const uint32_t* ranges, const uint8_t* refl, std::size_t width,
                                                std::size_t height, std::size_t& output_size);

}  // namespace comms
