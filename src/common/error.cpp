#include "robonex/common/error.hpp"

#include <cstdio>

namespace robonex {

std::string format_double(double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.17g", value);
    return buffer;
}

}  // namespace robonex
