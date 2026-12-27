// Random numbers that are the same with every compiler, so that a seed always means one flight.
// The standard only fixes the generator, not what std::normal_distribution makes of it.
#pragma once

#include <cmath>
#include <random>

class Noise {
public:
    explicit Noise(unsigned seed) : random_(seed) {}

    // Normally distributed, with this standard deviation.
    double operator()(double size) {
        if (has_spare_) {
            has_spare_ = false;
            return size * spare_;
        }
        // Box and Muller: two even numbers become two normal ones.
        const double radius = std::sqrt(-2 * std::log(even()));
        const double angle = 6.283185307179586 * even();
        spare_ = radius * std::sin(angle);
        has_spare_ = true;
        return size * radius * std::cos(angle);
    }

    double uniform(double low, double high) { return low + (high - low) * even(); }

private:
    double even() { return (static_cast<double>(random_()) + 0.5) / 4294967296.0; }  // between 0 and 1

    std::mt19937 random_;
    double spare_ = 0;
    bool has_spare_ = false;
};
