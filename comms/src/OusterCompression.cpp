#include "OusterCompression.hpp"

#include <memory>
#include <cstring>

#include <zstd.h>

namespace {

/**
 * @brief Difference a row-major uint32 range image modulo 2^32 and compress it with Zstd.
 *        Differences are stored as uint32 values, starting with the first range
 *        value unchanged. Decoding is Zstd decompression followed by cumulative
 *        uint32 addition in row-major order.
 * @param ranges Contiguous row-major range values, including zero-valued returns.
 * @param width Number of columns.
 * @param height Number of rows.
 * @param output_size Receives the number of compressed bytes, or zero on failure.
 * @return Owning pointer to the compressed bytes, or nullptr on failure.
 */
std::unique_ptr<uint8_t[]> compressRangeImage(const uint32_t* ranges, std::size_t width,
                                              std::size_t height, std::size_t& output_size) {
    output_size = 0;
    if (!ranges || width == 0 || height == 0) {
        return nullptr;
    }

    const std::size_t count = width * height;
    const std::size_t byte_count = count * sizeof(uint32_t);
    auto differences = std::make_unique<uint32_t[]>(count);
    uint32_t previous = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const uint32_t value = ranges[i];
        differences[i] = value - previous;
        previous = value;
    }

    const std::size_t capacity = ZSTD_compressBound(byte_count);
    if (ZSTD_isError(capacity)) return nullptr;
    auto compressed = std::make_unique<uint8_t[]>(capacity);
    const std::size_t size = ZSTD_compress(compressed.get(), capacity,
                                           differences.get(), byte_count, 1);
    if (ZSTD_isError(size)) return nullptr;
    output_size = size;
    return compressed;
}

std::unique_ptr<uint8_t[]> compressReflectivityImage(const uint8_t* refl, std::size_t refl_size, std::size_t& output_size) {

    output_size = 0;
    if (!refl || refl_size == 0) return nullptr;

    const std::size_t byte_count = refl_size * sizeof(uint8_t);
    const std::size_t capacity = ZSTD_compressBound(byte_count);

    if (ZSTD_isError(capacity)) return nullptr;

    auto compressed = std::make_unique<uint8_t[]>(capacity);
    const std::size_t size = ZSTD_compress(compressed.get(), capacity,
                                            refl, byte_count, 1);

    if (ZSTD_isError(size)) return nullptr;
    output_size = size;
    return compressed;
}

}

namespace comms {


std::unique_ptr<uint8_t[]> compressOusterImage(const uint32_t* ranges, const uint8_t* refl, std::size_t width,
                                                std::size_t height, std::size_t& output_size) {

    output_size = 0;

    std::size_t compressed_ranges_size = 0;
    auto compressed_ranges = compressRangeImage(ranges, width, height, compressed_ranges_size);

    std::size_t compressed_refl_size = 0;
    auto compressed_refl = compressReflectivityImage(refl, width*height, compressed_refl_size);

    if (!compressed_ranges || !compressed_refl) return nullptr;

    const uint32_t range_len = static_cast<uint32_t>(compressed_ranges_size);
    output_size = sizeof(uint32_t) + range_len + compressed_refl_size;
    auto combined = std::make_unique<uint8_t[]>(output_size);

    std::memcpy(combined.get(), &range_len, sizeof(uint32_t));
    std::memcpy(combined.get() + sizeof(uint32_t), compressed_ranges.get(), compressed_ranges_size);
    std::memcpy(combined.get() + sizeof(uint32_t) + compressed_ranges_size, compressed_refl.get(), compressed_refl_size);
    
    return combined;
}


}  // namespace comms
