#include "first_app.hpp"
#include "tactics_app.hpp"

// std
#include <cstdlib>
#include <iostream>
#include <string>
#include <stdexcept>

// Sin argumentos arranca el juego táctico. Con --mm arranca la demo de motion matching original.
int main(int argc, char** argv) {
  const bool motionMatchingDemo = argc > 1 && std::string(argv[1]) == "--mm";

  try {
    if (motionMatchingDemo) {
      lve::FirstApp app{};
      app.run();
    } else {
      lve::TacticsApp app{};
      app.run();
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
