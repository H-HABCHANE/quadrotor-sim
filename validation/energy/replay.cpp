#include "monitor.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

int main() try {
    energy::Calibration c{};
    std::string line;
    std::getline(std::cin, line);
    std::istringstream config(line);
    if (!(config >> c.kf >> c.arm_torque >> c.omega_max >> c.efficiency >> c.aux >> c.budget))
        throw std::invalid_argument("entête manquant");
    for (double& value : c.motor_eff)
        if (!(config >> value)) throw std::invalid_argument("gain absent");
    if (!(config >> std::ws).eof()) throw std::invalid_argument("entête trop long");
    energy::Monitor monitor(c);
    while (std::getline(std::cin, line)) {
        std::istringstream row(line);
        double t;
        energy::Motors w{};
        if (!(row >> t >> w[0] >> w[1] >> w[2] >> w[3]) || !(row >> std::ws).eof())
            throw std::invalid_argument("trame incomplète ou mal formée");
        monitor.sample(t, w);
    }
    if (monitor.count()<2) throw std::invalid_argument("journal trop court");
    std::cout << std::setprecision(17) << monitor.count() << ' ' << monitor.energy_wh()
              << ' ' << monitor.peak_w() << ' ' << monitor.reserve_wh() << '\n';
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
