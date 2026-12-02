#include "readiness.hpp"

#include <iostream>
#include <string>

int main()
{
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto request = support_readiness::Json::parse(line, nullptr, false);
    std::cout << (request.is_discarded() ?
      support_readiness::status("REJECT", "INVALID_JSON_OR_NONFINITE_LITERAL") :
      support_readiness::query(request)).dump() << '\n';
  }
}
