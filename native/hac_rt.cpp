#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace {
constexpr std::size_t terms = 7;
constexpr std::size_t joints = 6;
constexpr std::size_t observer_window = 32;
constexpr int observer_min_ticks = 4;
constexpr double observer_min_regressor = 0.025;
constexpr double observer_time_constant = 0.032;
constexpr double observer_max_rate_kg_s = 80.0;
constexpr double control_period = 0.004;
constexpr double min_payload_kg = 0.0;
constexpr double max_payload_kg = 5.0;
constexpr double torque_caps[joints] = {20.0, 20.0, 20.0, 8.0, 8.0, 8.0};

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

struct B601ObserverState {
    double damping[joints];
    double prev_dq[joints];
    double prev_mass[joints * joints];
    double prev_inc_mass[joints * joints];
    double prev_forces[2][joints];
    double applied[joints];
    double history[observer_window][2][joints];
    double sums[2][joints];
    double mass_kg;
    double raw_kg;
    double regressor_norm;
    int has_previous;
    int has_applied;
    int head;
    int count;
    double history_dt[observer_window];
    double total_dt;
};

extern "C" void b601_hac_de_infer(const double* error, const double* rate_error,
                                  const double* error_knots, const double* rate_knots,
                                  const double* surfaces, const double* pos_domain,
                                  const double* vel_domain, const double* torque_domain,
                                  double* correction) {
    for (std::size_t j = 0; j < joints; ++j) {
        const double* e_grid = error_knots + j * terms;
        const double* de_grid = rate_knots + j * terms;
        const double* surf = surfaces + j * terms * terms;
        const auto [row, u] = coordinate(error[j] / pos_domain[j], e_grid);
        const auto [col, v] = coordinate(rate_error[j] / vel_domain[j], de_grid);
        const auto cell = row * terms + col;
        const double lower = (1.0 - u) * surf[cell] + u * surf[cell + terms];
        const double upper = (1.0 - u) * surf[cell + 1] + u * surf[cell + terms + 1];
        correction[j] = torque_domain[j] * ((1.0 - v) * lower + v * upper);
    }
}

extern "C" void b601_observer_reset(B601ObserverState* state, const double* damping) {
    if (state == nullptr) {
        return;
    }
    for (std::size_t j = 0; j < joints; ++j) {
        state->damping[j] = (damping != nullptr) ? damping[j] : 0.0;
        state->prev_dq[j] = 0.0;
        state->prev_forces[0][j] = 0.0;
        state->prev_forces[1][j] = 0.0;
        state->applied[j] = 0.0;
        state->sums[0][j] = 0.0;
        state->sums[1][j] = 0.0;
    }
    for (std::size_t idx = 0; idx < joints * joints; ++idx) {
        state->prev_mass[idx] = 0.0;
        state->prev_inc_mass[idx] = 0.0;
    }
    for (std::size_t w = 0; w < observer_window; ++w) {
        state->history_dt[w] = 0.0;
        for (std::size_t ch = 0; ch < 2; ++ch) {
            for (std::size_t j = 0; j < joints; ++j) {
                state->history[w][ch][j] = 0.0;
            }
        }
    }
    state->mass_kg = 0.0;
    state->raw_kg = std::numeric_limits<double>::quiet_NaN();
    state->regressor_norm = 0.0;
    state->has_previous = 0;
    state->has_applied = 0;
    state->head = 0;
    state->count = 0;
    state->total_dt = 0.0;
}

extern "C" void b601_observer_record_applied(B601ObserverState* state, const double* applied_torque) {
    if (state == nullptr || applied_torque == nullptr) {
        return;
    }
    for (std::size_t j = 0; j < joints; ++j) {
        state->applied[j] = applied_torque[j];
    }
    state->has_applied = 1;
}

extern "C" double b601_observer_update(B601ObserverState* state, const double* dq,
                                       const double* mass, const double* bias,
                                       const double* inc_mass, const double* inc_bias,
                                       double* raw_kg_out, double* regressor_norm_out) {
    double cur_forces[2][joints];
    for (std::size_t j = 0; j < joints; ++j) {
        cur_forces[0][j] = bias[j] + state->damping[j] * dq[j];
        cur_forces[1][j] = inc_bias[j];
    }

    if (!state->has_previous || !state->has_applied) {
        for (std::size_t j = 0; j < joints; ++j) {
            state->prev_dq[j] = dq[j];
            state->prev_forces[0][j] = cur_forces[0][j];
            state->prev_forces[1][j] = cur_forces[1][j];
        }
        for (std::size_t idx = 0; idx < joints * joints; ++idx) {
            state->prev_mass[idx] = mass[idx];
            state->prev_inc_mass[idx] = inc_mass[idx];
        }
        state->has_previous = 1;
        if (raw_kg_out != nullptr) {
            *raw_kg_out = state->raw_kg;
        }
        if (regressor_norm_out != nullptr) {
            *regressor_norm_out = state->regressor_norm;
        }
        return state->mass_kg;
    }

    double delta_dq[joints];
    for (std::size_t j = 0; j < joints; ++j) {
        delta_dq[j] = dq[j] - state->prev_dq[j];
    }

    double sample[2][joints];
    for (std::size_t r = 0; r < joints; ++r) {
        double m_term = 0.0;
        double im_term = 0.0;
        const std::size_t row_off = r * joints;
        for (std::size_t c = 0; c < joints; ++c) {
            m_term += 0.5 * (state->prev_mass[row_off + c] + mass[row_off + c]) * delta_dq[c];
            im_term += 0.5 * (state->prev_inc_mass[row_off + c] + inc_mass[row_off + c]) * delta_dq[c];
        }
        const double imp0 = m_term + 0.5 * control_period * (state->prev_forces[0][r] + cur_forces[0][r]);
        const double imp1 = im_term + 0.5 * control_period * (state->prev_forces[1][r] + cur_forces[1][r]);
        sample[0][r] = control_period * state->applied[r] - imp0;
        sample[1][r] = imp1;
    }

    for (std::size_t j = 0; j < joints; ++j) {
        state->prev_dq[j] = dq[j];
        state->prev_forces[0][j] = cur_forces[0][j];
        state->prev_forces[1][j] = cur_forces[1][j];
    }
    for (std::size_t idx = 0; idx < joints * joints; ++idx) {
        state->prev_mass[idx] = mass[idx];
        state->prev_inc_mass[idx] = inc_mass[idx];
    }
    state->has_applied = 0;

    std::size_t slot = 0;
    if (state->count == static_cast<int>(observer_window)) {
        slot = static_cast<std::size_t>(state->head);
        for (std::size_t ch = 0; ch < 2; ++ch) {
            for (std::size_t j = 0; j < joints; ++j) {
                state->sums[ch][j] -= state->history[slot][ch][j];
            }
        }
        state->head = (state->head + 1) % static_cast<int>(observer_window);
    } else {
        slot = static_cast<std::size_t>((state->head + state->count) % static_cast<int>(observer_window));
        state->count += 1;
    }

    for (std::size_t ch = 0; ch < 2; ++ch) {
        for (std::size_t j = 0; j < joints; ++j) {
            state->history[slot][ch][j] = sample[ch][j];
            state->sums[ch][j] += sample[ch][j];
        }
    }

    double feat_sq = 0.0;
    double feat_dot_res = 0.0;
    const double win_dt = static_cast<double>(state->count) * control_period;
    for (std::size_t j = 0; j < joints; ++j) {
        const double denom = torque_caps[j] * win_dt;
        const double res = state->sums[0][j] / denom;
        const double feat = state->sums[1][j] / denom;
        feat_sq += feat * feat;
        feat_dot_res += feat * res;
    }
    state->regressor_norm = std::sqrt(feat_sq);

    if (state->count >= observer_min_ticks && state->regressor_norm >= observer_min_regressor) {
        state->raw_kg = feat_dot_res / feat_sq;
        const double target = std::clamp(state->raw_kg, min_payload_kg, max_payload_kg);
        const double gain = -std::expm1(-control_period / observer_time_constant);
        const double max_delta = control_period * observer_max_rate_kg_s;
        state->mass_kg += std::clamp(gain * (target - state->mass_kg), -max_delta, max_delta);
    } else {
        state->raw_kg = std::numeric_limits<double>::quiet_NaN();
    }

    if (raw_kg_out != nullptr) {
        *raw_kg_out = state->raw_kg;
    }
    if (regressor_norm_out != nullptr) {
        *regressor_norm_out = state->regressor_norm;
    }
    return state->mass_kg;
}

extern "C" double b601_observer_update_dt(B601ObserverState* state, const double* dq,
                                          const double* mass, const double* bias,
                                          const double* inc_mass, const double* inc_bias,
                                          double dt, int freeze_update,
                                          double* raw_kg_out, double* regressor_norm_out) {
    const double dt_eff = (std::isfinite(dt) && dt > 0.0)
        ? std::clamp(dt, 0.0005, 0.020)
        : control_period;

    double cur_forces[2][joints];
    for (std::size_t j = 0; j < joints; ++j) {
        cur_forces[0][j] = bias[j] + state->damping[j] * dq[j];
        cur_forces[1][j] = inc_bias[j];
    }

    if (!state->has_previous || !state->has_applied || freeze_update != 0) {
        for (std::size_t j = 0; j < joints; ++j) {
            state->prev_dq[j] = dq[j];
            state->prev_forces[0][j] = cur_forces[0][j];
            state->prev_forces[1][j] = cur_forces[1][j];
        }
        for (std::size_t idx = 0; idx < joints * joints; ++idx) {
            state->prev_mass[idx] = mass[idx];
            state->prev_inc_mass[idx] = inc_mass[idx];
        }
        state->has_previous = 1;
        if (freeze_update != 0) {
            state->has_applied = 0;
        }
        if (raw_kg_out != nullptr) {
            *raw_kg_out = state->raw_kg;
        }
        if (regressor_norm_out != nullptr) {
            *regressor_norm_out = state->regressor_norm;
        }
        return state->mass_kg;
    }

    double delta_dq[joints];
    for (std::size_t j = 0; j < joints; ++j) {
        delta_dq[j] = dq[j] - state->prev_dq[j];
    }

    double sample[2][joints];
    for (std::size_t r = 0; r < joints; ++r) {
        double m_term = 0.0;
        double im_term = 0.0;
        const std::size_t row_off = r * joints;
        for (std::size_t c = 0; c < joints; ++c) {
            m_term += 0.5 * (state->prev_mass[row_off + c] + mass[row_off + c]) * delta_dq[c];
            im_term += 0.5 * (state->prev_inc_mass[row_off + c] + inc_mass[row_off + c]) * delta_dq[c];
        }
        const double imp0 = m_term + 0.5 * dt_eff * (state->prev_forces[0][r] + cur_forces[0][r]);
        const double imp1 = im_term + 0.5 * dt_eff * (state->prev_forces[1][r] + cur_forces[1][r]);
        sample[0][r] = dt_eff * state->applied[r] - imp0;
        sample[1][r] = imp1;
    }

    for (std::size_t j = 0; j < joints; ++j) {
        state->prev_dq[j] = dq[j];
        state->prev_forces[0][j] = cur_forces[0][j];
        state->prev_forces[1][j] = cur_forces[1][j];
    }
    for (std::size_t idx = 0; idx < joints * joints; ++idx) {
        state->prev_mass[idx] = mass[idx];
        state->prev_inc_mass[idx] = inc_mass[idx];
    }
    state->has_applied = 0;

    std::size_t slot = 0;
    if (state->count == static_cast<int>(observer_window)) {
        slot = static_cast<std::size_t>(state->head);
        state->total_dt -= state->history_dt[slot];
        for (std::size_t ch = 0; ch < 2; ++ch) {
            for (std::size_t j = 0; j < joints; ++j) {
                state->sums[ch][j] -= state->history[slot][ch][j];
            }
        }
        state->head = (state->head + 1) % static_cast<int>(observer_window);
    } else {
        slot = static_cast<std::size_t>((state->head + state->count) % static_cast<int>(observer_window));
        state->count += 1;
    }

    state->history_dt[slot] = dt_eff;
    state->total_dt += dt_eff;
    for (std::size_t ch = 0; ch < 2; ++ch) {
        for (std::size_t j = 0; j < joints; ++j) {
            state->history[slot][ch][j] = sample[ch][j];
            state->sums[ch][j] += sample[ch][j];
        }
    }

    double feat_sq = 0.0;
    double feat_dot_res = 0.0;
    const double win_dt = std::max(state->total_dt, 1e-6);
    for (std::size_t j = 0; j < joints; ++j) {
        const double denom = torque_caps[j] * win_dt;
        const double res = state->sums[0][j] / denom;
        const double feat = state->sums[1][j] / denom;
        feat_sq += feat * feat;
        feat_dot_res += feat * res;
    }
    state->regressor_norm = std::sqrt(feat_sq);

    if (state->count >= observer_min_ticks && state->regressor_norm >= observer_min_regressor) {
        state->raw_kg = feat_dot_res / feat_sq;
        const double target = std::clamp(state->raw_kg, min_payload_kg, max_payload_kg);
        const double gain = -std::expm1(-dt_eff / observer_time_constant);
        const double max_delta = dt_eff * observer_max_rate_kg_s;
        state->mass_kg += std::clamp(gain * (target - state->mass_kg), -max_delta, max_delta);
    } else {
        state->raw_kg = std::numeric_limits<double>::quiet_NaN();
    }

    if (raw_kg_out != nullptr) {
        *raw_kg_out = state->raw_kg;
    }
    if (regressor_norm_out != nullptr) {
        *regressor_norm_out = state->regressor_norm;
    }
    return state->mass_kg;
}

extern "C" int b601_clamp_torque(const double* requested, const double* previous,
                                 const double* torque_limit, const double* torque_rate,
                                 double dt, double* output,
                                 unsigned char* torque_limited,
                                 unsigned char* rate_limited) {
    if (requested == nullptr || previous == nullptr || torque_limit == nullptr
            || torque_rate == nullptr || output == nullptr || !std::isfinite(dt) || dt < 0.0) {
        return 1;
    }
    for (std::size_t j = 0; j < joints; ++j) {
        if (!std::isfinite(requested[j]) || !std::isfinite(previous[j])
                || !std::isfinite(torque_limit[j]) || !std::isfinite(torque_rate[j])) {
            return 2;
        }
    }
    for (std::size_t j = 0; j < joints; ++j) {
        const double cap = torque_limit[j];
        const double slew = torque_rate[j] * dt;
        const double mag_clamped = std::clamp(requested[j], -cap, cap);
        const double final_tau = std::clamp(mag_clamped, previous[j] - slew, previous[j] + slew);
        output[j] = final_tau;
        if (torque_limited != nullptr) {
            torque_limited[j] = (requested[j] != mag_clamped) ? 1 : 0;
        }
        if (rate_limited != nullptr) {
            rate_limited[j] = (final_tau != mag_clamped) ? 1 : 0;
        }
    }
    return 0;
}
