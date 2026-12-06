#include <legged_interface/LeggedInterface.h>

#include <exception>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "Usage: prepare_colt_models TASK URDF REFERENCE\n";
    return 2;
  }
  try {
    legged::LeggedInterface interface(argv[1], argv[2], argv[3]);
    interface.setupOptimalControlProblem(argv[1], argv[2], argv[3], false);
    std::cout << "Model preparation complete" << std::endl;
  } catch (const std::exception& error) {
    std::cerr << "Model preparation failed: " << error.what() << std::endl;
    return 1;
  }
}
