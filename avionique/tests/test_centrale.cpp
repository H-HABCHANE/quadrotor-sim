// Un test par exigence de docs/phase10_avionique.md. Usage : test_centrale [EXG-ADC-nn]
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "atmosphere.hpp"
#include "centrale.hpp"

using namespace avionique;

namespace {
int failures = 0;
constexpr double kDt = 1.0 / 16;
const double kNan = std::numeric_limits<double>::quiet_NaN();

void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  ECHEC : %s\n", what);
    }
}
void near(double x, double ref, double tol, const char* what) {
    if (!(std::fabs(x - ref) <= tol)) {
        ++failures;
        std::printf("  ECHEC : %s = %.10g, attendu %.10g +/- %g\n", what, x, ref, tol);
    }
}
Inputs point(double h_ft, double mach, double sat) {
    const double ps = isa_pressure(h_ft * kFoot);
    return {ps, ps * (1 + ratio_from_mach(mach)), sat * (1 + 0.2 * mach * mach), kP0};
}
Outputs once(const Inputs& in) { return AirDataComputer{}.update(in, kDt); }

// Pressions publiées, U.S. Standard Atmosphere 1976 (altitudes géopotentielles).
void altitude() {
    near(once({101325, 101325, 288.15, kP0}).altitude_ft.value, 0, 1, "niveau de la mer");
    near(once({22632.06, 22632.06, 216.65, kP0}).altitude_ft.value, 11000 / kFoot, 1, "11 km");
    check(once(point(-2000, .3, 290)).altitude_ft.ok(), "borne basse du domaine");
    check(once(point(50000, .8, 216.65)).altitude_ft.ok(), "borne haute du domaine");
    near(pressure_altitude(5474.889), 20000, 0.5, "20 km (modèle d'atmosphère)");
}
void baro() {
    // Au sol, à 500 ft, avec le QNH local : l'altimètre lit l'altitude du terrain.
    Inputs in = point(800, .3, 288);
    in.qnh = isa_pressure(300 * kFoot);
    near(once(in).baro_altitude_ft.value, 500, 1e-6, "altitude QNH");
    in.qnh = 0;
    const auto o = once(in);
    check(o.baro_altitude_ft.status == Status::FailureWarning, "QNH invalide signalé");
    check(o.altitude_ft.ok() && o.cas_kt.ok(), "les autres sorties restent valides");
}
void cas() {
    // Au niveau de la mer en atmosphère standard, CAS = TAS = M a0.
    const auto o = once(point(0, 0.5, kT0));
    near(o.cas_kt.value, 0.5 * 661.4786, 0.05, "CAS au niveau de la mer");
    near(o.tas_kt.value, o.cas_kt.value, 1e-6, "CAS = TAS");
}
void mach() {
    // Rapports p/pt publiés, NACA Report 1135, tables d'écoulement subsonique.
    const double table[][2] = {{0.5, 0.84302}, {0.8, 0.65602}, {1.0, 0.52828}};
    for (const auto& [m, ratio] : table) near(mach_from_ratio(1 / ratio - 1), m, 1e-4, "Mach NACA 1135");
    near(once(point(35000, 0.8, 218.8)).mach.value, 0.8, 1e-9, "Mach en croisière");
}
void tas() {
    const auto o = once(point(35000, 0.8, 240));
    near(o.sat_k.value, 240, 1e-9, "SAT");
    near(o.tas_kt.value, 0.8 * std::sqrt(1.4 * 287.05287 * 240) / kKnot, 1e-6, "TAS");
}
void vertical_speed() {
    AirDataComputer adc;
    Outputs o;
    check(!adc.update(point(5000, .4, 280), kDt).vertical_speed_fpm.ok(), "premier pas sans vitesse verticale");
    for (int i = 1; i <= 160; ++i) o = adc.update(point(5000 + 1500 * i * kDt / 60, .4, 280), kDt);
    near(o.vertical_speed_fpm.value, 1500, 15, "montée stabilisée après 10 s");
}
void invalid_inputs() {
    for (double bad : {kNan, 0.0, -1.0, std::numeric_limits<double>::infinity()}) {
        Inputs in = point(10000, .5, 268);
        in.ps = bad;
        auto o = once(in);
        check(o.altitude_ft.status == Status::FailureWarning && o.cas_kt.status == Status::FailureWarning,
              "statique invalide");
        in = point(10000, .5, 268);
        in.pt = bad;
        o = once(in);
        check(o.altitude_ft.ok() && o.cas_kt.status == Status::FailureWarning, "totale invalide");
        in = point(10000, .5, 268);
        in.tat = bad;
        o = once(in);
        check(o.cas_kt.ok() && o.mach.ok() && o.tas_kt.status == Status::FailureWarning, "TAT invalide");
        check(AirDataComputer{}.update(point(10000, .5, 268), bad).altitude_ft.status == Status::FailureWarning,
              "pas de temps invalide");
    }
}
void domain() {
    check(once(point(51000, .8, 216.65)).altitude_ft.status == Status::NoComputedData, "trop haut");
    check(once(point(-2100, .3, 290)).altitude_ft.status == Status::NoComputedData, "trop bas");
    check(once(point(0, 25 / 661.4786, 288)).cas_kt.status == Status::NoComputedData, "CAS sous 30 kt");
    check(once(point(0, 35 / 661.4786, 288)).cas_kt.ok(), "CAS au-dessus de 30 kt");
    check(once(point(30000, 1.05, 229)).mach.status == Status::NoComputedData, "supersonique");
    Inputs in = point(5000, .3, 278);
    in.pt = in.ps - 500;
    check(once(in).cas_kt.status == Status::NoComputedData, "pression totale sous la statique");
}
void pitot_fault() {
    PressureLines lines;
    const Inputs low = point(10000, .45, 268), high = point(15000, .45, 258);
    lines.apply(low);
    lines.set_fault(Fault::PitotBlocked);
    const auto o = once(lines.apply(high));
    check(o.cas_kt.value > once(low).cas_kt.value + 20, "la CAS lue augmente en montée");
    near(o.altitude_ft.value, 15000, 1e-6, "altitude non touchée");
    lines.set_fault(Fault::PitotBlockedDrainOpen);
    check(!once(lines.apply(high)).cas_kt.ok(), "drain ouvert : plus de vitesse");
    lines.set_fault(Fault::None);
    near(once(lines.apply(high)).cas_kt.value, once(high).cas_kt.value, 1e-9, "retour à la normale");
}
void static_fault() {
    PressureLines lines;
    const Inputs high = point(15000, .45, 258), low = point(10000, .45, 268);
    lines.apply(high);
    lines.set_fault(Fault::StaticBlocked);
    AirDataComputer adc;
    adc.update(lines.apply(high), kDt);
    const auto o = adc.update(lines.apply(low), kDt);
    near(o.altitude_ft.value, 15000, 1e-6, "altitude figée");
    near(o.vertical_speed_fpm.value, 0, 1e-9, "vitesse verticale nulle");
    check(o.cas_kt.value > once(low).cas_kt.value + 20, "CAS surestimée en descente");
}
void disagree() {
    const Value a{250, Status::Normal}, b{256, Status::Normal}, close{254, Status::Normal}, none{};
    DisagreeMonitor m(5, 5);
    bool alert = false;
    for (int i = 0; i < 80; ++i) alert = m.update(a, b, kDt);  // exactement 5 s
    check(!alert, "pas d'alerte avant la confirmation");
    check(m.update(a, b, kDt), "alerte après 5 s");
    check(!m.update(a, close, kDt), "retour sous le seuil");
    for (int i = 0; i < 81; ++i) alert = m.update(a, none, kDt);
    check(alert, "voie valide contre voie invalide");
    for (int i = 0; i < 200; ++i) alert = m.update(none, none, kDt);
    check(!alert, "deux voies sans donnée : pas de désaccord");
}
void arinc() {
    // Mot de référence calculé hors du C++ : label 206, 250 kt = 4000 pas de 0,0625 kt, SSM 11, parité impaire.
    const Value v{250, Status::Normal};
    check(encode_bnr(kLabelCas, v) == 0x63E80061u, "mot CAS de 250 kt");
    for (const auto& f : {kLabelAltitude, kLabelCas, kLabelTas})
        for (double k : {-0.7, -0.01, 0.0, 0.3, 0.99}) {
            const double x = k * f.range;
            const auto w = encode_bnr(f, {x, Status::Normal}, 2);
            near(decode_bnr(f, w).value, x, 0.5000001 * f.range / std::ldexp(1.0, static_cast<int>(f.bits)), "aller-retour");
            for (int bit = 0; bit < 32; ++bit)
                check(decode_bnr(f, w ^ (1u << bit)).status == Status::FailureWarning, "bit inversé détecté");
        }
    check(decode_bnr(kLabelCas, encode_bnr(kLabelCas, {})).status == Status::NoComputedData, "SSM transmis");
    check(decode_bnr(kLabelCas, encode_bnr(kLabelCas, {2000, Status::Normal})).status == Status::FailureWarning,
          "dépassement signalé");
    check(!decode_bnr(kLabelTas, encode_bnr(kLabelCas, v)).ok(), "label inattendu rejeté");
}

struct Case { const char* id; void (*run)(); };
const Case kCases[] = {
    {"EXG-ADC-01", altitude}, {"EXG-ADC-02", baro}, {"EXG-ADC-03", cas}, {"EXG-ADC-04", mach},
    {"EXG-ADC-05", tas}, {"EXG-ADC-06", vertical_speed}, {"EXG-ADC-07", invalid_inputs},
    {"EXG-ADC-08", domain}, {"EXG-ADC-09", pitot_fault}, {"EXG-ADC-10", static_fault},
    {"EXG-ADC-11", disagree}, {"EXG-ADC-12", arinc}};
}  // namespace

int main(int argc, char** argv) {
    int ran = 0;
    for (const auto& c : kCases) {
        if (argc > 1 && std::string(argv[1]) != c.id) continue;
        const int before = failures;
        c.run();
        ++ran;
        std::printf("%s %s\n", c.id, failures == before ? "ok" : "ECHEC");
    }
    return ran && !failures ? 0 : 1;
}
