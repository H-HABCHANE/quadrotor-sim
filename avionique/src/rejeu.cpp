// Lit « ps pt tat qnh » (SI) sur l'entrée standard et écrit les sorties du calculateur.
// Chaque ligne est un point indépendant ; sert au contrôle croisé avec Python.
#include <cstdio>
#include <iostream>

#include "centrale.hpp"

int main() {
    avionique::Inputs in{};
    while (std::cin >> in.ps >> in.pt >> in.tat >> in.qnh) {
        avionique::AirDataComputer adc;
        const auto o = adc.update(in, 1.0 / 16);
        for (const auto& v : {o.altitude_ft, o.baro_altitude_ft, o.cas_kt, o.mach, o.sat_k, o.tas_kt})
            std::printf("%.12g %d ", v.value, static_cast<int>(v.status));
        std::printf("\n");
    }
    return std::cin.eof() ? 0 : 1;
}
