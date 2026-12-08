#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

namespace core {

template <std::size_t WindowSize>
class MedianFilter {
    static_assert(WindowSize > 0, "WindowSize must be greater than 0");

public:
    MedianFilter() = default;

    /// Adds a new sample and returns the updated median.
    double step(float sample) {
        buffer_[head_] = sample;
        head_ = (head_ + 1) % WindowSize;
        if (count_ < WindowSize) {
            ++count_;
        }
        return median();
    }

    /// Returns the current median without modifying the filter state.
    /// Returns T{} if no samples have been added yet.
    double median() const {
        if (count_ == 0) {
            return 0.0;
        }

        std::array<double, WindowSize> scratch;
        std::copy_n(buffer_.begin(), count_, scratch.begin());

        const std::size_t mid = count_ / 2;
        std::nth_element(scratch.begin(), scratch.begin() + mid, scratch.begin() + count_);

        if (count_ % 2 == 1) {
            return scratch[mid];
        }

        const double upper = scratch[mid];
        const double lower = *std::max_element(scratch.begin(), scratch.begin() + mid);
        return lower + (upper - lower) / 2.0;
    }

    void reset() noexcept {
        head_ = 0;
        count_ = 0;
    }

    std::size_t size() const noexcept { return count_; }
    constexpr std::size_t capacity() const noexcept { return WindowSize; }
    bool full() const noexcept { return count_ == WindowSize; }

private:
    std::array<double, WindowSize> buffer_{};
    std::size_t head_{0};
    std::size_t count_{0};
};

} // namespace core