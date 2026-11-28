#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {
constexpr std::size_t terms = 7;

struct Coordinate {
    std::size_t index;
    double fraction;
};

Coordinate coordinate(double value, const double* knots) {
    value = std::clamp(value, knots[0], knots[terms - 1]);
    const auto upper = std::upper_bound(knots + 1, knots + terms - 1, value);
    const auto index = static_cast<std::size_t>(upper - knots - 1);
    return {index, (value - knots[index]) / (knots[index + 1] - knots[index])};
}
}  // namespace

extern "C" void b601_hac_infer(std::size_t count, const double* error,
                               const double* rate_error, const double* error_knots,
                               const double* rate_knots, const double* surface,
                               double* output) {
    for (std::size_t sample = 0; sample < count; ++sample) {
        const auto [row, u] = coordinate(error[sample], error_knots);
        const auto [col, v] = coordinate(rate_error[sample], rate_knots);
        const auto cell = row * terms + col;
        const double lower = (1.0 - u) * surface[cell] + u * surface[cell + terms];
        const double upper = (1.0 - u) * surface[cell + 1] + u * surface[cell + terms + 1];
        output[sample] = (1.0 - v) * lower + v * upper;
    }
}
