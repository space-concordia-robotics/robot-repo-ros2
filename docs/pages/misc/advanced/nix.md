# Nix/NixOS

!!! warning inline end

    I have just copied my flake onto this page, and have not gone through and cleaned it up.
    There may be things in there that do not work for you.
    It may be outdated and some of the things no longer necessary.
    You are on your own here.

If you are using another Linux distro and do not wish to use Ubuntu,
another alternative is to use [nix-ros-overlay](https://github.com/lopsided98/nix-ros-overlay) as a flake.

This **IS NOT RECOMMENDED** for anyone who does not have a significant amount of experience using Linux, as you will likely run into issues that are much harder
to debug than if you were just using Ubuntu.

There is not a lot of documentation on doing this, so you will largely be on your own. You will break things, and will need to figure it out yourself.

However here is something that looks roughly like the flake that I (Will Free) use:

```nix title="flake.nix"
{
    inputs = {
        nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
        nixpkgs.follows = "nix-ros-overlay/nixpkgs";    # IMPORTANT!!!
        nixgl.url = "github:KeeTraxx/nixgl/fix-nvidia-kernel-param"; # temporary until upstream fixes issue with nixgl on latest nvidia driver (then revert to nix-community)
    };
    outputs = { self, nix-ros-overlay, nixpkgs, nixgl }:
        nix-ros-overlay.inputs.flake-utils.lib.eachDefaultSystem (system:
            let
                pkgs = import nixpkgs {
                    inherit system;
                    overlays = [
                        nix-ros-overlay.overlays.default
                        nixgl.overlay
                        (final: prev: {
                            python3Packages = prev.python3Packages.overrideScope (pyFinal: pyPrev: {
                                seabreeze = pyPrev.seabreeze.overrideAttrs (old: {
                                    setupPyBuildFlags = [];
                                });
                            });
                        })
                    ];
                    config.allowUnfree = true;
                };
                lib = pkgs.lib;
                llvm = pkgs.llvmPackages_latest;
                clangStdenv = llvm.stdenv;
                clangMoldStdenv = pkgs.stdenvAdapters.useMoldLinker clangStdenv;
                addPkgCflags = pkg: cflags: pkg.overrideAttrs ({ NIX_CFLAGS_COMPILE ? "", ... } : {
                    NIX_CFLAGS_COMPILE = toString ([ NIX_CFLAGS_COMPILE ] ++ cflags);
                });
                overrideRosStdenvClang = buildRosPackageClang: package: (package.override {
                    buildRosPackage = buildRosPackageClang;
                }).overrideAttrs ({ propagatedBuildInputs ? [], ... } : {
                    propagatedBuildInputs = propagatedBuildInputs ++ [ llvm.openmp ];
                });
                jazzy = pkgs.rosPackages.jazzy.overrideScope (rosSelf: rosSuper:
                let
                    buildRosPackageClang = rosSelf.buildRosPackage.override {
                        stdenv = clangMoldStdenv;
                    };
                    overrideStdenvClang = overrideRosStdenvClang buildRosPackageClang;
                in {
                    inherit clangMoldStdenv buildRosPackageClang overrideStdenvClang;
                } // pkgs.lib.mapAttrs (_: overrideStdenvClang) {
                    # build all of these larger packages with clang because it's faster than gcc

                    inherit (rosSuper)
                    # rtab map
                    rtabmap-conversions
                    rtabmap-demos
                    rtabmap-examples
                    rtabmap-launch
                    rtabmap-msgs
                    rtabmap-odom
                    rtabmap-python
                    rtabmap-ros
                    rtabmap-rviz-plugins
                    rtabmap-slam
                    #rtabmap-sync
                    rtabmap-util
                    #rtabmap-viz
                    ;

                    rtabmap-sync = rosSuper.rtabmap-sync.overrideAttrs ({ hardeningDisable ? [], ... } : {
                        hardeningDisable = hardeningDisable ++ [ "format" ];
                    });

                    rtabmap-viz = with pkgs; rosSuper.rtabmap-viz.overrideAttrs ({
                        nativeBuildInputs ? [],
                        postFixup ? "",
                        ...
                    } : {
                        nativeBuildInputs = nativeBuildInputs ++ [ qt6.wrapQtAppsHook ];
                        dontWrapQtApps = false;

                        postFixup = postFixup + ''
                            wrapQtApp $out/lib/rtabmap_viz/rtabmap_viz
                        '';
                    });

                    inherit (rosSuper)
                    gtsam

                    # octomap
                    octomap
                    octomap-mapping
                    octomap-msgs
                    octomap-ros
                    octomap-rviz-plugins
                    octomap-server

                    # grid map
                    grid-map
                    grid-map-cmake-helpers
                    #grid-map-core
                    grid-map-costmap-2d
                    grid-map-cv
                    grid-map-demos
                    grid-map-filters
                    grid-map-loader
                    grid-map-msgs
                    grid-map-octomap
                    grid-map-pcl
                    grid-map-ros
                    grid-map-rviz-plugin
                    grid-map-sdf
                    grid-map-visualization
                    ;

                    grid-map-core = addPkgCflags rosSuper.grid-map-core [ "-Wno-error=deprecated-copy-with-dtor" ];

                    inherit (rosSuper)
                    # nav2
                    nav2-amcl
                    nav2-behavior-tree
                    nav2-behaviors
                    #nav2-bringup # <---- currently broken when compiling with clang due to lopsided98/nix-ros-overlay#810
                    nav2-bt-navigator
                    #nav2-collision-monitor
                    nav2-common
                    nav2-constrained-smoother
                    nav2-controller
                    nav2-core
                    #nav2-costmap-2d
                    nav2-dwb-controller
                    nav2-graceful-controller
                    nav2-lifecycle-manager
                    nav2-loopback-sim
                    nav2-map-server
                    #nav2-mppi-controller # <---- broken with clang
                    nav2-navfn-planner
                    nav2-planner
                    nav2-regulated-pure-pursuit-controller
                    nav2-rotation-shim-controller
                    #nav2-route # <---- broken with clang
                    #nav2-rviz-plugins
                    nav2-simple-commander
                    nav2-smac-planner
                    nav2-smoother
                    nav2-theta-star-planner
                    nav2-util
                    nav2-velocity-smoother
                    nav2-voxel-grid
                    nav2-waypoint-follower
                    navigation2
                    dwb-core
                    dwb-critics
                    dwb-msgs
                    dwb-plugins
                    ;

                    nav2-collision-monitor = addPkgCflags rosSuper.nav2-collision-monitor [ "-Wno-error=overloaded-virtual" ];
                    nav2-costmap-2d = addPkgCflags rosSuper.nav2-costmap-2d [ "-Wno-error=inconsistent-missing-override" ];
                    nav2-rviz-plugins = addPkgCflags rosSuper.nav2-rviz-plugins [ "-Wno-error=inconsistent-missing-override" ];
                    ;

                    ouster-ros = with pkgs; rosSuper.ouster-ros.overrideAttrs ({ cmakeFlags ? [], buildInputs ? [], ... } : {
                        cmakeFlags = [
                            #(lib.cmakeBool "BUILD_VIZ" true)
                            (lib.cmakeBool "BUILD_PCAP" true)
                            #(lib.cmakeBool "BUILD_OSF" true)
                            (lib.cmakeBool "BUILD_EXAMPLES" false)
                        ];

                        buildInputs = buildInputs ++ [ libpcap libnl ];
                    });

                    ros2-fmt-logger = rosSuper.ros2-fmt-logger.override {
                        fmt = pkgs.fmt_9;
                    };
                });
            in {
                devShells =
                let
                    mkShellClangMold = pkgs.mkShell.override {
                        # todo: clang/mold stdenv is currently broken due to lopsided98/nix-ros-overlay#810
                        #stdenv = pkgs.stdenvAdapters.useMoldLinker clangStdenv;
                        stdenv = pkgs.stdenvAdapters.useMoldLinker pkgs.stdenv;
                    };
                in {
                    default = mkShellClangMold {
                        name = "Jazzy ROS environment";

                        hardeningDisable = [ "fortify" ];

                        packages = with pkgs; with jazzy; let
                            dev-tools = [
                                (with python3Packages; pkgs.colcon.withExtensions [
                                    colcon-alias colcon-rerun colcon-ros-cargo
                                ])
                                python3Packages.rosdep
                                vcs2l

                                cmake
                                gnumake
                                ninja
                                meson

                                cmake-lint

                                llvm.clang-tools
                                llvm.clang
                                llvm.libstdcxxClang
                                llvm.libllvm
                                llvm.libcxx
                                llvm.openmp

                                mold

                                cppcheck
                                valgrind
                                heaptrack

                                apitrace

                                # debugger
                                llvm.lldb
                                gdb

                                abi-dumper
                                abi-compliance-checker

                                cppreference-doc
                                doxygen
                                doxygen_gui

                                python-cmake-module

                                rosidl-core-generators

                                include-what-you-use

                                mypy
                                pyright
                                ruff
                                ty
                                black
                                python3Packages.flake8

                                #stm32cubemx
                                neocmakelsp
                            ];

                            gstreamer-packages = (with gst_all_1; [
                                    gstreamer
                                    gst-plugins-base
                                    gst-plugins-good
                                    gst-plugins-bad
                                    gst-plugins-ugly
                                    gst-plugins-rs # currently (as of 2026-10-14) does not build the webrtc plugin. building manually takes a long time and I'm lazy
                                    gst-rtsp-server
                                    gst-devtools
                                    gst-libav
                                ]) ++ [

                                # why does the rtsp server package need these?
                                libselinux
                                libsepol
                                libsysprof-capture
                                libunwind
                                orc
                                python3Packages.pygobject3
                            ];

                            simulation-packages = [
                                ros-gz
                                ros-gz-image
                                gz-launch-vendor
                                gz-ros2-control
                            ];

                            autonomy-packages = [
                                #perception
                                nav2-core
                                nav2-route
                                nav2-bringup
                                nav2-rviz-plugins
                                navigation2
                                #slam-toolbox
                                robot-localization
                                fusioncore-core
                                fusioncore-ros
                                fusioncore-gazebo
                                rtabmap
                                rtabmap-rviz-plugins
                                rtabmap-ros
                                spatio-temporal-voxel-layer

                                aruco-ros
                                aruco-opencv

                                moveit

                                imu-pipeline
                            ];

                            visualisation-packages = [
                                rqt
                                rqt-gui
                                rqt-common-plugins
                                rqt-tf-tree
                                rqt-controller-manager
                                rqt-image-overlay
                                rqt-image-overlay-layer
                                rqt-moveit
                                rqt-joint-trajectory-controller
                                rqt-robot-dashboard
                                rqt-robot-monitor
                                rqt-robot-steering

                                rviz2
                                rviz-common
                                rviz-imu-plugin
                                rviz-satellite
                                rviz-visual-tools
                                rviz-2d-overlay-plugins
                                #(distro.battery-state-rviz-overlay or null)
                                polygon-rviz-plugins
                                vision-msgs-rviz-plugins
                                #cartographer-rviz
                                #scenario-execution-rviz

                                #mapviz
                                #mapviz-plugins
                                #tile-map
                            ];

                            mkdocs-packages = [
                                python3Packages.pygments
                                # these are all necessary for the imaging plugins.
                                cairosvg
                                freetype
                                libjpeg
                                libpng
                                libz
                                pngquant
                            ];

                            multimedia-packages = [
                                sdl3
                                sdl3-ttf
                                sdl3-image
                                libxcursor
                                libxscrnsaver
                                libxtst
                                mesa
                                libglvnd
                                # x11
                                libxext
                                libxcb
                                libxau
                                libxdmcp
                                libx11
                                libxkbcommon
                                # wayland
                                wayland
                                wayland-protocols
                                wayland-scanner
                                libdecor

                                alsa-lib

                                libwebp
                                libuv
                                glfw

                                opencv4
                                ffmpeg
                            ];

                        in [
                            (buildEnv {
                                paths = [
                                    ros-core
                                    ament-cmake
                                    ament-cmake-core
                                    # TODO: check if these are still broken on jazzy
                                    #ros-workspace # <--- broken (needs some kind of funny fix with ament?)
                                    #desktop-full # <--- broken
                                    xacro
                                    ffmpeg-image-transport
                                    urdf-launch

                                    # control-msgs
                                    controller-manager
                                    ros2-control
                                    ros2-controllers

                                    camera-info-manager
                                    camera-info-manager-py

                                    ros2-fmt-logger

                                    twist-mux
                                    twist-stamper
                                    teleop-twist-joy
                                    teleop-twist-keyboard

                                    example-interfaces

                                    ublox

                                    ament-cmake
                                    ament-cmake-python
                                    ament-index-python

                                    python3Packages.colorlog
                                    python3Packages.pyqt5

                                    python3Packages.seabreeze
                                    python3Packages.pyusb
                                    python3Packages.pandas
                                ]
                                ++ dev-tools
                                ++ gstreamer-packages
                                ++ simulation-packages
                                ++ autonomy-packages
                                ++ visualisation-packages
                                ++ mkdocs-packages
                                ++ multimedia-packages
                                ;
                            })
                        ];
                    };
                };
            });

    nixConfig = {
        extra-substituters = [
            "https://cache.nixos.org"
            "https://nix-community.cachix.org"
            "https://ros.cachix.org"
            "https://attic.iid.ciirc.cvut.cz/ros"
        ];
        extra-trusted-public-keys = [
            "cache.nixos.org-1:6NCHdD59X431o0gWypbMrAURkbJ16ZPMQFGspcDShjY="
            "nix-community.cachix.org-1:mB9FSh9qf2dCimDSUo8Zy7bkq5CX+/rkCWyvRCYg3Fs="
            "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo="
            "ros:JR95vUYsShSqfA1VTYoFt1Nz6uXasm5QrcOsGry9f6Q="
        ];
    };
}
```

I also didn't want to commit this file to the repository, as it's not relevant to others, so I had to do an incredibly nasty workaround because the nix flake
hates not being added to git:\
I have 2 folders, `~/Programming/C++/robot-repo-ros2/` and `~/Programming/C++/robot-repo-ros2.flake/`. the `robot-repo-ros2.flake` folder is a git repo with the
`flake.nix` and `nix/` in it. And then, the `robot-repo-ros2` folder has a symlink to `flake.nix` and `nix/` in `robot-repo-ros2.flake`. This stops nix from
complaining.
I also have the following `.envrc` file:

```bash
use flake ../robot-repo-ros2.flake --impure

source install/local_setup.bash
```

Some specific things to note:

- Not included here are the various `depthai-*` packages. This is because they require a variety of patches in order to make them work, which I do not want to
  dump onto this page.
- I will not be explaining this, and if you choose to use this, you will largely be on your own.
  If you can make sense of this, then it may be viable for you to use it.
  Otherwise, I do not recommend using this.
