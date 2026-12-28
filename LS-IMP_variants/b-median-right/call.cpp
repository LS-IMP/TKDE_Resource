#include "parallel.h"
#include <filesystem>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) {
    if (argc < 4 || argc > 7) {
        std::cerr << "Usage: LS-IMP model.mps output_dir seconds [baseline|dynamic|dynamic_resume] [threads] [dynamic_pool_size]\n";
        return 2;
    }
    try {
        const std::string mode = argc > 4 ? argv[4] : "dynamic_resume";
        if (mode != "baseline" && mode != "dynamic" && mode != "dynamic_resume")
            throw std::invalid_argument("unknown partition mode");
        const int threads = argc > 5 ? std::stoi(argv[5]) : 32;
        const int k = argc > 6 ? std::stoi(argv[6]) : 100;
        const double limit = std::stod(argv[3]);
        if (!std::isfinite(limit) || limit <= 0 || threads < 1 || k < 2)
            throw std::invalid_argument("invalid resource limit or pool size");
        std::filesystem::create_directories(argv[2]);
        ParallelSolver solver(argv[1], argv[2], limit, threads, mode != "baseline", k, mode == "dynamic_resume");
        solver.Solve();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
