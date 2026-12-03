// SPDX-License-Identifier: Apache-2.0
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "contact_window_interface_offline/window_safety.hpp"

using aruco_precision_landing_cpp::TerminalNominalControl;
using aruco_precision_landing_cpp::TerminalNominalModel;

TerminalNominalControl read_command(char ** values)
{
  Eigen::Vector4d command;
  for (int i = 0; i < command.size(); ++i) {
    std::size_t end;
    const std::string value(values[i]);
    command(i) = std::stod(value, &end);
    if (end != value.size()) {throw std::invalid_argument("COMMAND_COMPONENT");}
  }
  return {command(0), command.tail<3>()};
}

int main(int argc, char ** argv)
{
  if (argc != 9) {return 2;}
  try {
    const auto prior = read_command(argv + 1);
    const auto request = read_command(argv + 5);
    const auto projected = aruco_precision_landing_cpp::window_safety::project(prior, request);
    if (!projected) {
      std::cout << "REJECTED\n";
      return 0;
    }
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
              << TerminalNominalModel::pack_control(*projected).transpose() << '\n';
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
