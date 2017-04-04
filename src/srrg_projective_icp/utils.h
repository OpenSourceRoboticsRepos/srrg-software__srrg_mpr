#pragma once
#include <fstream>
#include <iostream>
#include <string>

namespace srrg_projective_icp {
//! returns the current time in milliseconds
double getTime();

//! prints a null terminated array od strings
void printBanner(const char** banner, std::ostream& os = std::cout);

inline bool fileExists(const std::string& name) {
  std::ifstream f(name.c_str());
  return f.good();
}

}  // namespace srrg_projective_icp
