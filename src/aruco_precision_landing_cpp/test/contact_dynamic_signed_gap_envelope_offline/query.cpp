#include "envelope.hpp"

#include <iostream>

int main()
{
  std::string line;
  while (std::getline(std::cin,line)) {
    const auto request = support_domain::Json::parse(line,nullptr,false);
    try {
      std::cout << signed_gap::evaluate_signed(request).dump() << '\n';
    } catch (const support_domain::Unsupported &) {
      std::cerr << "Signed interval domain/intersection failure at decision "
                << request.value("decision_s",0.) << '\n';
      return 1;
    }
  }
}
