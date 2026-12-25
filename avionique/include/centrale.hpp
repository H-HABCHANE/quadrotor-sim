#pragma once
// Centrale anémométrique (Air Data Computer) : pressions et température -> paramètres de vol.
#include <cstdint>

namespace avionique {

enum class Status : std::uint8_t { FailureWarning = 0, NoComputedData = 1, Normal = 3 };

struct Value {
    double value = 0;
    Status status = Status::NoComputedData;
    bool ok() const { return status == Status::Normal; }
};

struct Inputs {
    double ps;   // pression statique, Pa
    double pt;   // pression totale, Pa
    double tat;  // température totale, K
    double qnh;  // calage altimétrique, Pa
};

struct Outputs {
    Value altitude_ft;        // altitude-pression (calage 1013,25 hPa)
    Value baro_altitude_ft;   // altitude corrigée du QNH
    Value cas_kt;             // vitesse conventionnelle
    Value mach;
    Value sat_k;              // température statique
    Value tas_kt;             // vitesse vraie
    Value vertical_speed_fpm;
};

class AirDataComputer {
public:
    // Un pas de calcul. Sans allocation ni exception : appelable dans une boucle temps réel.
    Outputs update(const Inputs& in, double dt) noexcept;
    void reset() noexcept { *this = AirDataComputer{}; }

private:
    bool has_previous_ = false;
    double previous_ft_ = 0;
    double rate_fpm_ = 0;
};

// Pannes des prises de pression, placées en amont du calculateur.
enum class Fault { None, PitotBlocked, PitotBlockedDrainOpen, StaticBlocked };

class PressureLines {
public:
    void set_fault(Fault fault) noexcept { fault_ = fault; }
    // Remplace les pressions vraies par celles que voit le calculateur.
    Inputs apply(Inputs truth) noexcept;

private:
    Fault fault_ = Fault::None;
    double last_ps_ = 0, last_pt_ = 0;
};

// Alerte si deux voies diffèrent plus que le seuil pendant toute la durée de confirmation.
class DisagreeMonitor {
public:
    DisagreeMonitor(double threshold, double delay_s) noexcept
        : threshold_(threshold), delay_(delay_s) {}
    bool update(const Value& a, const Value& b, double dt) noexcept;

private:
    double threshold_, delay_, elapsed_ = 0;
};

// Mot ARINC 429 au format BNR : bit 1 = poids faible de l'entier renvoyé.
struct BnrFormat {
    unsigned label;   // octal
    double range;     // pleine échelle
    unsigned bits;    // bits de données, signe exclu
};
constexpr BnrFormat kLabelAltitude{0203, 131072, 17};
constexpr BnrFormat kLabelCas{0206, 1024, 14};
constexpr BnrFormat kLabelTas{0210, 2048, 15};

std::uint32_t encode_bnr(const BnrFormat& format, const Value& value, unsigned sdi = 0) noexcept;
Value decode_bnr(const BnrFormat& format, std::uint32_t word) noexcept;  // FailureWarning si parité ou label faux
}  // namespace avionique
