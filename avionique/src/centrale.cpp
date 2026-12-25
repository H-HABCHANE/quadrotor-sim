#include "centrale.hpp"

#include <cmath>

#include "atmosphere.hpp"

namespace avionique {
namespace {
constexpr double kMinAltitudeFt = -2000, kMaxAltitudeFt = 50000;
constexpr double kMinCasKt = 30;
constexpr double kRateFilterS = 1.0;
constexpr double kAltitudeMarginFt = 1e-6;  // arrondi aux bornes du domaine

bool positive(double x) { return std::isfinite(x) && x > 0; }
Value normal(double x) { return {x, Status::Normal}; }
Value failure() { return {0, Status::FailureWarning}; }

unsigned parity(std::uint32_t w) {
    unsigned n = 0;
    for (; w; w &= w - 1) ++n;
    return n & 1u;
}

// Le label est émis poids fort en premier : il est donc inversé dans les bits 1 à 8.
std::uint32_t reverse8(unsigned x) {
    std::uint32_t r = 0;
    for (int i = 0; i < 8; ++i) r |= ((x >> i) & 1u) << (7 - i);
    return r;
}
}  // namespace

Outputs AirDataComputer::update(const Inputs& in, double dt) noexcept {
    Outputs out;  // tout est « No Computed Data » au départ
    const bool ps_ok = positive(in.ps), pt_ok = positive(in.pt), dt_ok = positive(dt);

    if (!ps_ok || !dt_ok) {
        reset();
        out.altitude_ft = out.baro_altitude_ft = out.cas_kt = out.mach = failure();
        out.sat_k = out.tas_kt = out.vertical_speed_fpm = failure();
        return out;
    }

    const double altitude = pressure_altitude(in.ps) / kFoot;
    if (altitude < kMinAltitudeFt - kAltitudeMarginFt || altitude > kMaxAltitudeFt + kAltitudeMarginFt) {
        reset();
        return out;
    }
    out.altitude_ft = normal(altitude);

    if (!std::isfinite(in.qnh) || in.qnh < 74500 || in.qnh > 110000)
        out.baro_altitude_ft = failure();
    else
        out.baro_altitude_ft = normal(altitude - pressure_altitude(in.qnh) / kFoot);

    if (has_previous_) {
        const double raw = (altitude - previous_ft_) * 60 / dt;
        rate_fpm_ += dt / (kRateFilterS + dt) * (raw - rate_fpm_);
        out.vertical_speed_fpm = normal(rate_fpm_);
    }
    previous_ft_ = altitude;
    has_previous_ = true;

    if (!pt_ok) {
        out.cas_kt = out.mach = out.sat_k = out.tas_kt = failure();
        return out;
    }
    const double qc = in.pt - in.ps;
    if (qc <= 0) return out;
    const double mach = mach_from_ratio(qc / in.ps);
    const double cas = sound_speed(kT0) * mach_from_ratio(qc / kP0) / kKnot;
    if (cas < kMinCasKt || mach > 1) return out;
    out.cas_kt = normal(cas);
    out.mach = normal(mach);

    if (!positive(in.tat)) {
        out.sat_k = out.tas_kt = failure();
        return out;
    }
    const double sat = in.tat / (1 + 0.2 * mach * mach);
    out.sat_k = normal(sat);
    out.tas_kt = normal(mach * sound_speed(sat) / kKnot);
    return out;
}

Inputs PressureLines::apply(Inputs truth) noexcept {
    // Une prise bouchée conserve la dernière pression reçue avant la panne.
    if (fault_ != Fault::StaticBlocked) last_ps_ = truth.ps;
    if (fault_ != Fault::PitotBlocked) last_pt_ = truth.pt;
    if (fault_ == Fault::PitotBlockedDrainOpen) last_pt_ = truth.ps;
    truth.ps = last_ps_;
    truth.pt = last_pt_;
    return truth;
}

bool DisagreeMonitor::update(const Value& a, const Value& b, double dt) noexcept {
    // Une voie valide face à une voie invalide est aussi un désaccord.
    const bool disagree = a.ok() != b.ok()
        || (a.ok() && b.ok() && std::fabs(a.value - b.value) > threshold_);
    elapsed_ = disagree ? elapsed_ + dt : 0;
    return elapsed_ > delay_;
}

std::uint32_t encode_bnr(const BnrFormat& f, const Value& v, unsigned sdi) noexcept {
    Status status = v.status;
    std::int64_t n = 0;
    if (status == Status::Normal) {
        const double steps = v.value / f.range * std::ldexp(1.0, static_cast<int>(f.bits));
        const double limit = std::ldexp(1.0, static_cast<int>(f.bits));
        if (std::isfinite(steps) && std::round(steps) >= -limit && std::round(steps) < limit)
            n = std::llround(steps);
        else
            status = Status::FailureWarning;
    }
    // Complément à deux : signe au bit 29, poids fort au bit 28.
    const std::uint32_t mask = (1u << (f.bits + 1)) - 1;
    const std::uint32_t data = (static_cast<std::uint32_t>(n) & mask) << (28 - f.bits);
    std::uint32_t w = reverse8(f.label) | ((sdi & 3u) << 8) | data
        | (static_cast<std::uint32_t>(status) << 29);
    if (!parity(w)) w |= 1u << 31;  // parité impaire
    return w;
}

Value decode_bnr(const BnrFormat& f, std::uint32_t w) noexcept {
    if (!parity(w) || (w & 0xFFu) != reverse8(f.label)) return failure();
    const unsigned ssm = (w >> 29) & 3u;
    if (ssm != static_cast<unsigned>(Status::Normal))
        return {0, ssm == 0 ? Status::FailureWarning : Status::NoComputedData};
    const std::uint32_t mask = (1u << (f.bits + 1)) - 1;
    std::int64_t n = (w >> (28 - f.bits)) & mask;
    if (n >> f.bits) n -= std::int64_t{1} << (f.bits + 1);
    return normal(static_cast<double>(n) * f.range / std::ldexp(1.0, static_cast<int>(f.bits)));
}
}  // namespace avionique
