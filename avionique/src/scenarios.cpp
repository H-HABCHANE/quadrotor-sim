// Exercices de panne : deux voies, la première en panne à 60 s, la seconde saine.
// La trajectoire est imposée (l'avion ne réagit pas à ce que lit le pilote).
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "atmosphere.hpp"
#include "centrale.hpp"

using namespace avionique;

namespace {
constexpr double kDt = 1.0 / 16, kFaultTime = 60, kEnd = 360;

struct Scenario {
    const char* name;
    Fault fault;
    double start_ft, rate_fpm;
};

void run(const Scenario& s, const std::string& dir) {
    std::ofstream out(dir + "/avionique_" + s.name + ".csv");
    out << "t,altitude_vraie_ft,cas_vraie_kt,altitude1_ft,cas1_kt,cas1_statut,vz1_fpm,"
           "altitude2_ft,cas2_kt,alerte_vitesse,alerte_altitude\n";
    PressureLines lines;
    AirDataComputer adc1, adc2;
    DisagreeMonitor speed(5, 5), altitude(200, 5);
    const double cas = 250;
    bool v_before = false, z_before = false;
    for (int i = 0; i <= static_cast<int>(kEnd / kDt); ++i) {
        const double t = i * kDt;
        const double h = s.start_ft + (t > kFaultTime ? s.rate_fpm * (t - kFaultTime) / 60 : 0);
        Inputs in{};
        in.ps = isa_pressure(h * kFoot);
        const double qc = kP0 * ratio_from_mach(cas * kKnot / sound_speed(kT0));
        in.pt = in.ps + qc;
        const double mach = mach_from_ratio(qc / in.ps);
        in.tat = isa_temperature(h * kFoot) * (1 + 0.2 * mach * mach);
        in.qnh = kP0;
        if (t > kFaultTime) lines.set_fault(s.fault);
        const Outputs a = adc1.update(lines.apply(in), kDt), b = adc2.update(in, kDt);
        const bool v = speed.update(a.cas_kt, b.cas_kt, kDt);
        const bool z = altitude.update(a.altitude_ft, b.altitude_ft, kDt);
        if (i % 16 == 0 || v != v_before || z != z_before) {
            char line[256];
            std::snprintf(line, sizeof line, "%.4f,%.2f,%.2f,%.2f,%.3f,%d,%.1f,%.2f,%.3f,%d,%d\n", t, h,
                          cas, a.altitude_ft.value, a.cas_kt.value, static_cast<int>(a.cas_kt.status),
                          a.vertical_speed_fpm.value, b.altitude_ft.value, b.cas_kt.value, v, z);
            out << line;
        }
        v_before = v;
        z_before = z;
    }
    if (!out) throw std::runtime_error("écriture impossible");
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage : adc_scenarios <dossier>\n";
        return 2;
    }
    try {
        for (const Scenario& s : {Scenario{"pitot_montee", Fault::PitotBlocked, 10000, 2000},
                                  Scenario{"pitot_draine", Fault::PitotBlockedDrainOpen, 10000, 0},
                                  Scenario{"statique_descente", Fault::StaticBlocked, 20000, -2000}})
            run(s, argv[1]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
