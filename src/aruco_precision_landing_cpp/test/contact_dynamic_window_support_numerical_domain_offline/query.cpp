#include "screen.hpp"

#include <iostream>
#include <string>

int main()
{
  std::string line;
  while (std::getline(std::cin,line)) {
    const auto request = support_domain::Json::parse(line,nullptr,false);
    std::cout << support_domain::query(request).dump() << '\n';
  }
}
