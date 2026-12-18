# Flexiv RDK

![CMake Badge](https://github.com/flexivrobotics/flexiv_rdk/actions/workflows/cmake.yml/badge.svg)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)

Flexiv RDK (Robotic Development Kit), a key component of the Flexiv Robotic Software Platform, is a powerful development toolkit that enables the users to create complex and customized robotic applications using APIs that provide both low-level real-time (RT) and high-level non-real-time (NRT) access to Flexiv robots.

## References

[Flexiv RDK Home Page](https://www.flexiv.com/software/rdk) is the main reference. It contains important information including user manual and API documentation. The instructions below serve as a quick reference, and you can find the full documentation at [Flexiv RDK Manual](https://www.flexiv.com/software/rdk/manual).

## LLM Guidance

For AI-assisted code generation in this repository, see [AGENTS.md](AGENTS.md).

## Environment Compatibility

| **OS**                | **Platform**    | **C++ compiler kit** | **Python interpreter** |
| --------------------- | --------------- | -------------------- | ---------------------- |
| Linux (Ubuntu 22.04+) | x86_64, aarch64 | GCC   v11.4+         | 3.10, 3.12, 3.14       |
| macOS 14+             | arm64           | Clang v16.0+         | 3.10, 3.12             |
| Windows 10+           | x86_64          | MSVC  v14.2+         | 3.10, 3.12             |
| QNX 8.0.3+            | x86_64, aarch64 | QCC   v12.2+         | Not supported          |

## Important Notice

Before trying to run any RDK program, please make sure to carefully go through the [First Time Setup](https://www.flexiv.com/software/rdk/manual/index.html#first-time-setup) chapter in RDK Manual. Otherwise, you might run into blocking issues.

## Security

Robots running software v3.12 or later offer secure connection: once it is enabled on the robot and the client credentials exported from it are passed to `rdk::Robot`, the communication between RDK and the robot is authenticated and encrypted. Secure connection is off by default, and without it the communication is neither authenticated nor encrypted, so the robot and the computer running RDK must then be connected through an isolated network. Keep the robot network isolated in either case. See [SECURITY.md](SECURITY.md) for how to set up secure connection, deployment guidance, supported versions, and how to report a vulnerability, and [RELEASING.md](RELEASING.md) for how to verify a release.

## Quick Start - Python

### Install the Python package

On all supported platforms, the Python package of RDK and its dependencies for a specific Python version can be installed using the `pip` module:

    python3.x -m pip install numpy flexivrdk

Note: replace `3.x` with a specific Python version.

### Use the installed Python package

After the `flexivrdk` Python package is installed, it can be imported from any Python script. Test with the following commands in a new Terminal, which should start Flexiv RDK:

    python3.x
    import flexivrdk
    robot = flexivrdk.Robot("Rizon4-123456")

The program will start searching for a robot with serial number `Rizon4-123456`, and will exit after a couple of seconds if the specified robot is not found in the local network.

### Run example Python scripts

To run an example Python script in this repo:

    cd flexiv_rdk/example_py
    python3.x <example-name>.py <robot-sn>

For example:

    python3.10 ./basics1_display_robot_states.py Rizon4-123456

## Quick Start - C++

### Prepare build tools

#### Linux

1. Install compiler kit using package manager:

       sudo apt install build-essential

2. Install CMake using package manager:

       sudo apt install cmake

#### macOS

1. Install compiler kit using `xcode` tool:

       xcode-select 

   This will invoke the installation of Xcode Command Line Tools, then follow the prompted window to finish the installation.

2. Install CMake and GnuPG using package manager:

       brew install cmake gnupg

#### Windows

1. Install compiler kit: Download and install Microsoft Visual Studio 2019 (MSVC v14.2) or above. Choose "Desktop development with C++" under the *Workloads* tab during installation. You only need to keep the following components for the selected workload:
   * MSVC ... C++ x64/x86 build tools (Latest)
   * C++ CMake tools for Windows
   * Windows 10 SDK or Windows 11 SDK, depending on your actual Windows version
2. Install CMake: Download `cmake-3.x.x-windows-x86_64.msi` from [CMake download page](https://cmake.org/download/) and install the msi file. The minimum required version is 3.16.3. **Add CMake to system PATH** when prompted, so that `cmake` and `cmake-gui` command can be used from Command Prompt or a bash emulator.
3. Install bash emulator: Download and install [Git for Windows](https://git-scm.com/install/windows), which comes with a bash emulator Git Bash. The following steps are to be carried out in this bash emulator.

#### QNX

1. Prepare a host computer with Ubuntu 22.04 or higher.
2. Download and install [QNX SDP 8.0.3](https://blackberry.qnx.com/en/products/foundation-software/qnx-software-development-platform) to the host computer. You'll need a trial or commercial license.
3. Install CMake on the host computer using package manager:

       sudo apt install cmake

### Install the C++ library

The following steps are mostly the same on all supported platforms, with some variations.

RDK is shipped as a self-contained shared library: all of its thirdparty dependencies except Eigen
are statically embedded into it and their symbols are hidden, so Eigen is the only dependency a user
application has to install, and it can freely use its own version of any other library.

1. Choose a directory for installing the C++ library of RDK and its dependencies. This directory can be under system path or not, depending on whether you want RDK to be globally discoverable by CMake. For example, a new folder named `rdk_install` under the home directory.
2. In a new Terminal, run the provided script to compile and install the dependencies to the installation directory chosen in step 1:

       cd flexiv_rdk/thirdparty

   On non-QNX:

       bash build_and_install_dependencies.sh ~/rdk_install

   On QNX:

       source <qnx-sdp-dir>/qnxsdp-env.sh
       bash build_and_install_dependencies.sh ~/rdk_install $(nproc) <path-to-qnx-toolchain-file>

   Note: the QNX toolchain files are located under `flexiv_rdk/cmake` directory, with one for x86_64 target and one for aarch64 target.

3. In the same Terminal, configure the `flexiv_rdk` CMake project:

       cd flexiv_rdk
       mkdir build && cd build

   On non-QNX:

       cmake .. -DCMAKE_INSTALL_PREFIX=~/rdk_install

   On QNX:

       cmake .. -DCMAKE_INSTALL_PREFIX=~/rdk_install -DCMAKE_TOOLCHAIN_FILE=<path-to-qnx-toolchain-file>

   Note: `-D` followed by `CMAKE_INSTALL_PREFIX` sets the absolute path of the installation directory, which should be the one chosen in step 1.

   This step downloads the prebuilt library from the GitHub release and verifies it against the release's GPG-signed checksums, which requires `gpg`. It comes with Ubuntu and Git for Windows; on macOS, install it with `brew install gnupg`. See [RELEASING.md](RELEASING.md#automatic-verification-at-build-time) for details.

4. Install `flexiv_rdk` C++ library to `CMAKE_INSTALL_PREFIX` path, which may or may not be globally discoverable by CMake depending on the location:

       cd flexiv_rdk/build
       cmake --build . --target install --config Release

### Use the installed C++ library

After the library is installed as `flexiv_rdk` CMake target, it can be linked from any other CMake projects. Using the provided `flexiv_rdk-examples` project for instance:

    cd flexiv_rdk/example
    mkdir build && cd build

On non-QNX:

    cmake .. -DCMAKE_PREFIX_PATH=~/rdk_install
    cmake --build . --config Release -j 4

On QNX:

    cmake .. -DCMAKE_PREFIX_PATH=~/rdk_install -DCMAKE_TOOLCHAIN_FILE=<path-to-qnx-toolchain-file>
    cmake --build . --config Release -j 4

Note: `-D` followed by `CMAKE_PREFIX_PATH` tells the user project's CMake where to find the installed C++ library. This argument can be skipped if the RDK library and its dependencies are installed to a globally discoverable location.

### Run example C++ programs

To run an example C++ program compiled during the previous step:

    cd flexiv_rdk/example/build

On Linux and macOS:

    LD_LIBRARY_PATH=~/rdk_install/lib ./<example-name> <robot-sn>

On Windows using Command Prompt:

    set PATH=%USERPROFILE%\rdk_install\bin;%PATH%
    Release\<example-name>.exe <robot-sn>

On Windows using a bash emulator:

    export PATH="$USERPROFILE/rdk_install/bin:$PATH"
    ./Release/<example-name>.exe <robot-sn>

Note:

1. Replace `<robot-sn>` with the actual serial number of the robot, for example `Rizon4-123456`.
2. `LD_LIBRARY_PATH` or `PATH` is used to specify where the RDK shared library and the shared libraries of the dependencies are installed.
3. Root privilege is required if the real-time scheduler API `flexiv::rdk::Scheduler` is used in the program.

## API Documentation

The complete and detailed API documentation can be found at [Flexiv RDK APIs](https://www.flexiv.com/software/rdk/api). The page shows the latest release by default. You can view previous releases using the dropdown menu at the top right corner.
