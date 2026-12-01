# robonex_sdk
RoboNex robot SDK for C++.

### Build environment
* OS  (Ubuntu 22.04 LTS)
* CPU  (x86_64)
* Compiler  (gcc version 11.4.0)

### Environment Setup

Before building the SDK, ensure the following dependencies are installed:

- CMake (version 3.16 or higher)
- GCC (C++17)
- nlohmann-json (version 3.10 or higher)
- GoogleTest (tests only)

You can install the required packages on Ubuntu 22.04 with:

```bash
sudo apt-get update
sudo apt-get install -y cmake g++ build-essential nlohmann-json3-dev libgtest-dev
```

### Build

To build the SDK and its tests inside this repository:

```bash
mkdir build
cd build
cmake ..
make
ctest --output-on-failure
```

### Build examples

To build the examples inside this repository:

```bash
mkdir build
cd build
cmake .. -DBUILD_EXAMPLES=ON
make
./example/read_imu /dev/ttyUSB0 921600
```

### Use without cloning

Let CMake fetch and build the SDK inside your project (needs git and a C++17 compiler; tests and examples stay off, and
nlohmann-json is downloaded when it is not installed):

```cmake
include(FetchContent)
FetchContent_Declare(robonex_sdk
  GIT_REPOSITORY https://github.com/Humanoid-Project/robonex_sdk.git
  GIT_TAG v3.2.1)
FetchContent_MakeAvailable(robonex_sdk)
target_link_libraries(my_app PRIVATE robonex_sdk::robonex_sdk)
```

### Installation

To build your own application with the SDK, you can install the robonex_sdk to your system directory:

```bash
mkdir build
cd build
cmake ..
sudo make install
```

Or install robonex_sdk to a specified directory:

```bash
mkdir build
cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/robonex
sudo make install
```

Import it into your CMake project with:

```cmake
find_package(robonex_sdk 3.2 REQUIRED)
target_link_libraries(my_app PRIVATE robonex_sdk::robonex_sdk)
```

Note that if you install the library to a directory other than a system directory, add it to "${CMAKE_PREFIX_PATH}" so
that cmake can find it with "find_package()".

### Notice
The Python SDK is [robonex_sdk_python](https://github.com/Humanoid-Project/robonex_sdk_python).

Licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE). Copyright 2026 RoboNex. See [NOTICE](NOTICE).