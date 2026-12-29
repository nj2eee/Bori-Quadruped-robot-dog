#include <iostream>
#include <iomanip>
#include "bori_gait.h"

// No ROS graph or actuator output. Each input line is one 10 ms sample.
int main(int argc, char** argv) {
    if (argc != 4 && argc != 9) return 1;
    try {
        BoriGait gait(argv[1], std::stod(argv[2]));
        if (argc == 4 && std::string(argv[3]) == "performance")
            gait.trot = BoriGait::performance;
        if (argc == 9)
            gait.trot = {std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]),
                         std::stod(argv[7]), std::stod(argv[8])};
        const double period = std::string(argv[3]) == "performance"
            ? BoriGait::run_period : std::stod(argv[3]);
        for (const auto& name : gait.cmd.name) std::cout << name << ' ';
        std::cout << '\n' << std::setprecision(15);
        double x, y, turn;
        while (std::cin >> x >> y >> turn) {
            gait.advance(.01, x, y, turn, period);
            for (double value : gait.cmd.position) std::cout << value << ' ';
            std::cout << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
