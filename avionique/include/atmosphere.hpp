#pragma once
// Atmosphère standard (ISA) jusqu'à 20 km d'altitude géopotentielle, unités SI.
#include <cmath>

namespace avionique {
constexpr double kP0 = 101325.0;       // Pa
constexpr double kT0 = 288.15;         // K
constexpr double kG0 = 9.80665;        // m/s²
constexpr double kR = 287.05287;       // J/(kg.K)
constexpr double kGamma = 1.4;
constexpr double kLapse = 0.0065;      // K/m, troposphère
constexpr double kTropopause = 11000;  // m
constexpr double kFoot = 0.3048;
constexpr double kKnot = 1852.0 / 3600.0;

inline double sound_speed(double temperature) { return std::sqrt(kGamma * kR * temperature); }

inline double isa_temperature(double h) {
    return kT0 - kLapse * (h < kTropopause ? h : kTropopause);
}

inline double isa_pressure(double h) {
    const double n = kG0 / (kR * kLapse);
    if (h <= kTropopause) return kP0 * std::pow(1 - kLapse * h / kT0, n);
    const double t = isa_temperature(kTropopause);
    return kP0 * std::pow(t / kT0, n) * std::exp(-kG0 * (h - kTropopause) / (kR * t));
}

// Altitude-pression : inverse de isa_pressure.
inline double pressure_altitude(double p) {
    const double n = kG0 / (kR * kLapse);
    const double t = isa_temperature(kTropopause);
    const double p11 = kP0 * std::pow(t / kT0, n);
    if (p >= p11) return kT0 / kLapse * (1 - std::pow(p / kP0, 1 / n));
    return kTropopause - kR * t / kG0 * std::log(p / p11);
}

// Écoulement isentropique subsonique : pression d'impact qc = pt - ps.
inline double mach_from_ratio(double qc_over_p) {
    return std::sqrt(5 * (std::pow(qc_over_p + 1, 2.0 / 7.0) - 1));
}
inline double ratio_from_mach(double mach) { return std::pow(1 + 0.2 * mach * mach, 3.5) - 1; }
}  // namespace avionique
