# SCRB Rover Code

This repository contains the code for the NVIDIA Jetson for the SCRB software team.

## Getting Started

To get started, please read our online documentation found at: https://space-concordia-robotics.github.io/

This documentation is derived from the `docs/` folder, so you can also read it from within your IDE.

## Building

In order to build the project, you need to first clone all the dependencies:

```bash
vcs import external < external.repos
```

This uses `git clone` to clone all the repositories in `external.repos` to `external`

Then, you can build everything using `colcon`

## Repository Structure

The repository is split up into several packages, based on application.
Some packages that are similar have been grouped into folders to help keep things organized.

Each package/group should have a more in-depth explanation of their purpose.\
However, here are a few important ones to get you started:

- `hardware/`: This folder contains any lower level code for interfacing with the hardware, for example hardware interfaces, controller interfaces, etc.
- `inverse-kinematics/`: This folder contains everything related to inverse kinematics.
- `cmake-utils`: This package contains shared CMake scripts for all of our packages.
- `common-util`: This package contains common utilities shared between many of our packages.
- `autonomy`: This package contains autonomy-related code.
- `launch-util`: Utilities for writing launch scripts.
- `rover-bringup`: This package contains launch scripts to run the rover.
- `rover-description`: This package contains configuration & hardware descriptions for our rover.
- `rover-msgs`: This package is used for any custom message types specific to our rover.

## License

This project lis licensed under the [MIT license](./LICENSE).
