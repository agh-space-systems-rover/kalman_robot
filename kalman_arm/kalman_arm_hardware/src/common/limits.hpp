#pragma once
#include <algorithm>

template<typename T>
struct Limits{
    T min{};
    T max{};

    constexpr T clamp(T value) const {
        return std::clamp(value, min, max);
    }

    constexpr bool isWithin(T value) const {
        return value >= min && value <= max;
    }
};