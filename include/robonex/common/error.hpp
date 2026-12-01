#pragma once

#include <stdexcept>
#include <string>

namespace robonex {

class BusMapError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

std::string format_double(double value);

}  // namespace robonex
