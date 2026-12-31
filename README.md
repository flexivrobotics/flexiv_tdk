# Flexiv TDK

[![CMake](https://github.com/flexivrobotics/flexiv_tdk/actions/workflows/cmake.yml/badge.svg)](https://github.com/flexivrobotics/flexiv_tdk/actions/workflows/cmake.yml)
[![Version](https://img.shields.io/badge/version-2.2-blue.svg)]()
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)

**Flexiv TDK (Teleoperation Development Kit)** is an SDK for building custom robot-to-robot or device-to-robot teleoperation applications with Flexiv's adaptive robots. It enables synchronized, force-guided motion using **high-fidelity perceptual feedback** and supports both **LAN** (Local Area Network) and **WAN** (Internet) connections.

## Contact-Rich Manipulation Benchmarks

Flexiv TDK has been recognized on the [Manipulation Net Peg-in-Hole Leaderboard](https://manipulation-net.org/leaderboards/peg_in_hole.html). The [Manipulation Net](https://manipulation-net.org) is a public benchmark for robotic manipulation in the real world at scale with any robot at any time and anywhere. This provides external evidence for the contact-rich manipulation capability relevant to TDK use cases, including compliant insertion, alignment, and force-sensitive teleoperation workflows.

🎬 **[Flexiv's TDK | Teleoperation Made Simple](https://www.youtube.com/watch?v=H0e9FSZIa14)**  
*(Click image below to play)*  
<p align="center">
  <a href="https://www.youtube.com/watch?v=H0e9FSZIa14" target="_blank">
    <img src="https://img.youtube.com/vi/H0e9FSZIa14/hqdefault.jpg" alt="TDK Demo 1" width="350" style="margin-right:10px;" />
  </a>
  <a href="https://www.youtube.com/watch?v=udkddqxth5Q" target="_blank">
    <img src="https://img.youtube.com/vi/udkddqxth5Q/hqdefault.jpg" alt="TDK Demo 2" width="350" />
  </a>
</p>

---

## References

[Flexiv TDK Page](https://flexivrobotics.github.io/flexiv_tdk/v2/) is the main reference for this line. The site opens on v2, and the header can switch to [v1](https://flexivrobotics.github.io/flexiv_tdk/v1/). The instructions below serve as a quick reference, and you can find the full documentation at [Flexiv TDK Manual](https://flexivrobotics.github.io/flexiv_tdk/v2/user-manual/overview/).

---



## ✅ Compatibility


| OS            | Processor       | Languages   | Compiler Requirements            | Python Versions  |
| ------------- | --------------- | ----------- | -------------------------------- | ---------------- |
| Ubuntu 22.04+ | x86_64, aarch64 | C++, Python | GCC ≥ 9.4, CMake ≥ 3.16.3        | 3.10, 3.12, 3.14 |
| macOS 14+     | arm64           | C++, Python | Apple Clang ≥ 15, CMake ≥ 3.16.3 | 3.10, 3.12       |


> 💡 Need support for other platforms? [Contact Flexiv](https://www.flexiv.com/contact).

---

## 🚀 Quick Start - Python

### 1. Install the Python package

On all supported platforms, the Python package of TDK and its dependencies for a specific Python version can be installed using the `pip` module:

```
python3.x -m pip install flexivtdk==2.2.0
```

NOTE: replace `3.x` with a specific Python version.

### 2. Use the installed Python package

After the `flexivtdk` Python package is installed, it can be imported from any Python script. Test with the following commands in a new Terminal, which should start Flexiv TDK:

```
python3.x
import flexivtdk
flexivtdk.__version__ 
```



### 3.🕒 System Clock Sync

Accurate time sync is critical for teleop over the internet. For WAN teleop, there are two edge computers, one acting as a server and the other as a client, and the system time of these two computers needs to be calibrated. 

Note: This is only required for **WAN** Teleoperation, users can skip this section if only using LAN teleoperation.

#### Ubuntu

1. Install & Start chrony

```bash
sudo apt install chrony -y
systemctl status chrony  # Should show "active (running)"
```
2. Check Sync Accuracy
```bash
chronyc tracking | grep 'System time\|RMS offset'
```

System time: the instantaneous offset between local system clock and NTP reference

RMS offset: the long-term average offset (root mean square) over time


| Network Condition | Good (ms) | Acceptable (ms) | Poor (ms) |
| ----------------- | --------- | --------------- | --------- |
| System time       | < 1       | 1 - 10          | > 10      |
| RMS offset        | < 5       | 5 - 20          | > 20      |


3. Force Immediate Sync (if needed)
```bash
sudo chronyc burst 4/4
sudo chronyc makestep
```

🔄 After network changes (e.g., Wi-Fi → Ethernet), restart:

```bash
sudo systemctl restart chronyd
sleep 5
sudo chronyc makestep
```
4. Learn more: [Chrony Documentation](https://chrony-project.org/)

#### macOS

Use [ChronyControl](https://www.whatroute.net/chronycontrol.html) to install and run chrony. It disables macOS automatic time setting so that chronyd can discipline the system clock.

1. Install ChronyControl

```bash
brew install --cask chronycontrol
open -a ChronyControl
```

2. Install and start chronyd

In ChronyControl, click the padlock to authenticate, then open **Settings** and run **Install Configuration**, **Install chronyd**, and **Start chronyd**. The clock hub turns green when chronyd is synchronized.

3. Check Sync Accuracy

```bash
/usr/local/bin/chronyc tracking | grep 'System time\|RMS offset'
```

Use the same Good / Acceptable / Poor thresholds as Ubuntu. ChronyControl installs `chronyc` to `/usr/local/bin`. If Homebrew `chrony` is also installed, plain `chronyc` may resolve to `/opt/homebrew/bin/chronyc` instead.

4. Force Immediate Sync (if needed)

```bash
sudo /usr/local/bin/chronyc burst 4/4
sudo /usr/local/bin/chronyc makestep
```

These commands must talk to ChronyControl's `chronyd` through `/usr/local/bin/chronyc`. Using Homebrew `chronyc` falls back to a local UDP port, and `burst` / `makestep` then fail with `501 Not authorised`.

After a network change (e.g., Wi-Fi → Ethernet), restart chronyd from ChronyControl **Settings**, wait a few seconds, then run `sudo /usr/local/bin/chronyc makestep`. Both the WAN server and client computers must be synchronized.

### 4. Enable Real-Time Privileges for Non-root Users

To allow a regular user to create high-priority (real-time) threads without `sudo`, configure system to apply real-time and nice priority limits:

```bash
echo "${USER}    -   rtprio    99" | sudo tee -a /etc/security/limits.conf
echo "${USER}    -   nice     -20" | sudo tee -a /etc/security/limits.conf
echo "${USER} soft memlock unlimited" | sudo tee -a /etc/security/limits.conf
echo "${USER} hard memlock unlimited" | sudo tee -a /etc/security/limits.conf
```

Log out and log back in (or reboot) for the settings to take effect.

### 5. Run example Python scripts

To run an example Python script in this repo:

```bash
cd flexiv_tdk/example_py
python3.x <example_name>.py [arguments]
```

Check each example’s source code for usage details.

## 🚀 Quick Start - C++

The TDK is distributed as a modern CMake project named `flexiv_tdk`.

### 1. Install Build Dependencies
```bash
sudo apt install build-essential cmake cmake-qt-gui -y
```

### 2. Choose an Installation Directory

Example: `~/tdk_install`

### 3. Build & Install Third-Party Dependencies
```bash
cd flexiv_tdk/thirdparty
bash build_and_install_dependencies.sh ~/tdk_install
```

### 4. Configure & Install TDK
```bash
cd flexiv_tdk
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=~/tdk_install
cmake --build . --target install --config Release
```
> 🌐 Internet connection to GitHub is required for  [3. Build & Install Third-Party Dependencies](#3-build--install-third-party-dependencies) and [4. Configure & Install TDK](#4-configure--install-tdk).

### 5. Link TDK in Your Project

After the TDK library is installed, it can be found as a CMake target and linked to from other CMake projects. Using the provided examples project for instance:

```bash
cd flexiv_tdk/example
mkdir build && cd build
cmake .. -DCMAKE_PREFIX_PATH=~/tdk_install
cmake --build . --config Release -j 4
```

NOTE: `-D` followed by `CMAKE_INSTALL_PREFIX` tells the user project's CMake where to find the installed TDK library. 

### 6. Run Examples

CMake records the install `lib` directory in the example's rpath at link time, so Linux and macOS can run the binary directly:

```bash
cd flexiv_tdk/example/build
./<program_name> [arguments]
```

`LD_LIBRARY_PATH` / `DYLD_LIBRARY_PATH` is not required in this setup. TDK also looks up `libflexiv_rdk` next to itself (`$ORIGIN` / `@loader_path`).

If the loader still cannot find `libflexiv_tdk` or `libflexiv_rdk`, rebuild the examples with `-DCMAKE_PREFIX_PATH` pointing at the **same** prefix used to install TDK and RDK (do not install into the source `lib/` folder). As a fallback:

```bash
# Linux
LD_LIBRARY_PATH=~/tdk_install/lib ./<program_name> [arguments]

# macOS
DYLD_LIBRARY_PATH=~/tdk_install/lib ./<program_name> [arguments]
```

The install `lib` directory must contain both `libflexiv_tdk` and `libflexiv_rdk` (`.so` on Linux, `.dylib` on macOS). 

Check each example’s source code for usage details.

## License

Flexiv TDK is licensed under the [Apache License 2.0](LICENSE).

The prebuilt `libflexiv_tdk` library statically embeds spdlog and fmt
(MIT) and Eclipse Zenoh. Upstream Zenoh is dual-licensed Apache-2.0 OR
EPL-2.0; **this SDK redistributes Zenoh under Apache-2.0 only**. Notices
and license texts: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## 📚 API Documentation

The v2 C++ API documentation is at [API Reference](https://flexivrobotics.github.io/flexiv_tdk/v2/api/). Use the version dropdown on that page to switch between v2 releases. The latest v2 release is at [Doxygen API (latest)](https://flexivrobotics.github.io/flexiv_tdk/v2/api/doxygen/index.html). v1 documentation is published separately at [v1](https://flexivrobotics.github.io/flexiv_tdk/v1/).
