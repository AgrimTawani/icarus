# Dependencies

Everything Icarus needs and where its version is fixed. Supported system: **Ubuntu 24.04, x86_64**
([`platform.json`](../../config/dependencies/platform.json)). Install steps: [Getting started](../guides/GETTING-STARTED.md).

## Tested computer

Ubuntu 24.04, AMD Ryzen 7 7435HS, 16 GB RAM, NVIDIA RTX 4050 Laptop GPU with 6 GB.

## Tools

| Tool | Version |
| --- | --- |
| Python | 3.12 |
| C++ | 17 |
| CMake | 3.16 or newer |
| Gazebo | Harmonic (gz-sim 8, checked with 8.15.0) |

## Outside source code

Fixed in [`third_party.lock.json`](../../config/dependencies/third_party.lock.json). Placed in `third_party/`.

| Project | Commit | Downloaded by |
| --- | --- | --- |
| ArduPilot | `14c871f2732c` | `bootstrap --profile simulation` |
| ArduPilot Gazebo plugin | `082a0fe231f6` | Same. Icarus adds a battery patch |
| llama.cpp | `1af554f8fc78` | `setup-model-runtime`. Icarus adds one patch |

## Ubuntu packages

Installed by [`bootstrap`](../../scripts/bootstrap). Versions come from Ubuntu and the Gazebo package source.

| Profile | Packages |
| --- | --- |
| Every profile, tools | `build-essential` `ccache` `cmake` `curl` `git` `jq` `ninja-build` `pkg-config` `protobuf-compiler` `protobuf-compiler-grpc` `python3-dev` `python3-pip` `python3-venv` |
| Every profile, C++ | `libgrpc++-dev` `libprotobuf-dev` `libssl-dev` `libyaml-cpp-dev` `libgz-transport13-dev` `libgz-msgs10-dev` |
| `simulation` and `all` | `gz-harmonic` `libgz-sim8-dev` `astyle` `autoconf` `automake` `g++` `gawk` `libcurl4-openssl-dev` `libeigen3-dev` `libfmt-dev` `libfreetype6-dev` `libgstreamer1.0-dev` `libgstreamer-plugins-base1.0-dev` `libgtk-3-dev` `libopencv-dev` `libspdlog-dev` `libtool` `libtool-bin` `libwxgtk3.2-dev` `make` `python3-pexpect` `python3-wxgtk4.0` `rapidjson-dev` `screen` `xterm` and GStreamer plugins (`libav`, `bad`, `good`, `ugly`, `tools`) |
| `setup-model-runtime` | `build-essential` `cmake` `git` `ccache` `libcurl4-openssl-dev`, and `nvidia-cuda-toolkit` if missing |

An NVIDIA driver must already be installed for local models.

## Python packages

| File | Goes to | Packages |
| --- | --- | --- |
| [`core.txt`](../../requirements/core.txt) | `.venv` | grpcio-tools 1.83.1, grpcio 1.83.1, httpx 0.28.1, jsonschema 4.26.0, msgpack 1.1.2, Pillow 12.3.0, protobuf 7.36.1, psutil 7.2.2, pydantic 2.13.5, PyYAML 6.0.3 |
| [`dev.txt`](../../requirements/dev.txt) | `.venv` | core, mypy 2.3.1, numpy 2.5.3, pytest 9.1.1, pytest-asyncio 1.4.0, ruff 0.16.7 |
| [`ml.txt`](../../requirements/ml.txt) | `.venv` | core, accelerate 1.15.0, bitsandbytes 0.50.2, datasets 5.0.1, huggingface-hub 1.31.0, jupyterlab 4.6.3, pandas 3.0.5, peft 0.20.0, pyarrow 25.0.1, tensorboard 2.21.0, torch 2.14.0, transformers 5.17.0, trl 1.13.0, **ultralytics 8.3.0** |
| [`ardupilot.txt`](../../requirements/ardupilot.txt) | `third_party/ardupilot/.venv` | attrdict3 2.0.2, dronecan 1.0.27, empy 3.3.4, flake8 7.3.0, geocoder 1.38.1, intelhex 2.3.0, junitparser 5.0.3, lxml 6.1.3, matplotlib 3.11.1, MAVProxy 1.8.74, numpy 2.5.3, opencv-python 5.0.0.93, packaging 26.3, psutil 7.2.2, ptyprocess 0.7.0, pygame 2.6.1, pymavlink 2.4.49, pyparsing 3.3.2, pyserial 3.5, PyYAML 6.0.3, scipy 1.18.1, tabulate 0.10.0, wsproto 1.3.2 |

Only direct packages are pinned. What those packages pull in is not.

## Models and worlds

Not in Git.

| Item | Used for | Notes |
| --- | --- | --- |
| Qwen3.5-4B Q4_K_M + projector | Local LLM and VLM | Checksums in `config/dcm/agent-runtime.json` |
| Qwen2.5-VL-3B Q4_K_M + projector | Older VLM | Required by the camera setup script |
| YOLO11 (`yolo11s` default) | Detection | **AGPL-3.0**; research only here |
| Gazebo `actor` model | People in `edge-vision` | CC-BY-4.0 |
| AirSim Blocks 1.8.0 | Simple AirSim world | Checksum in `config/simulation/airsim/` |
| AirVLN cities | Realistic AirSim worlds | CC BY-NC 4.0: non-commercial only |

Licences and sources: [Third-party](THIRD-PARTY.md). Icarus itself has no licence file yet.

## Not used

ROS 2, TensorRT, Mission Planner and the Pixhawk firmware compiler are not installed or needed.

## Containers

| File | Builds |
| --- | --- |
| `containers/Dockerfile.dev` | `dev` profile. Built by CI |
| `containers/Dockerfile.simulation` | `simulation` profile. Started by hand |
