#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace energy {
using Motors = std::array<double, 4>;
struct Calibration {
    double kf, arm_torque, omega_max, efficiency, aux, budget;
    Motors motor_eff;
};

class Monitor {
    Calibration c_;
    double last_t_ = 0, last_p_ = 0, wh_ = 0, peak_ = 0;
    unsigned count_ = 0;

    static bool positive(double x) { return std::isfinite(x) && x > 0; }

public:
    explicit Monitor(Calibration c) : c_(c) {
        if (!positive(c.kf) || !positive(c.arm_torque) || !positive(c.omega_max)
            || !positive(c.budget) || !positive(c.efficiency) || c.efficiency > 1
            || !std::isfinite(c.aux) || c.aux < 0)
            throw std::invalid_argument("calibration invalide");
        for (auto k : c.motor_eff)
            if (!positive(k)) throw std::invalid_argument("gain moteur invalide");
    }

    // Le rejeu traite un échantillon à la fois. Une trame rejetée ne change pas le bilan.
    void sample(double time, const Motors& omega) {
        if (!std::isfinite(time) || (count_ && time <= last_t_))
            throw std::invalid_argument("horodatage invalide");
        double power = c_.aux;
        for (unsigned j = 0; j < omega.size(); ++j) {
            double w = omega[j];
            if (!std::isfinite(w) || w < 0 || w > c_.omega_max + 1e-8)
                throw std::invalid_argument("vitesse moteur invalide");
            power += c_.arm_torque * c_.kf * c_.motor_eff[j] * w*w*w / c_.efficiency;
        }
        const double wh = count_ ? wh_ + (time-last_t_)*(power+last_p_)/7200. : 0.;
        if (!std::isfinite(wh) || !std::isfinite(power))
            throw std::overflow_error("bilan non fini");
        wh_ = wh;
        last_t_ = time;
        last_p_ = power;
        if (power > peak_) peak_ = power;
        ++count_;
    }

    unsigned count() const { return count_; }
    double energy_wh() const { return wh_; }
    double peak_w() const { return peak_; }
    double reserve_wh() const { return c_.budget - wh_; }
};
}  // namespace energy
