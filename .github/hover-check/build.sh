#!/bin/bash
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive
cd /ws/drone/code/jetson-openvins-ego
if [[ "$1" == copter || "$1" == original ]]; then
    apt-get -o Acquire::Retries=3 update -qq
    apt-get install -qq -y --no-install-recommends git ca-certificates build-essential python3 python3-dev python3-future python3-empy python3-lxml python3-numpy python3-pexpect python3-setuptools python3-yaml python3-pip pkg-config libtool libxml2-dev libxslt1-dev zlib1g-dev
    out=dependencies/arducopter-sitl
    if [[ "$1" == original ]]; then out=dependencies/arducopter-control; fi
    mkdir -p "$out"
    dest=$PWD/$out
    (
        mkdir /ap && cd /ap
        git init -q
        git remote add origin https://github.com/ArduPilot/ardupilot.git
        git fetch -q --depth=1 origin 92b0cd788ec29406f26c6f9c31d5ceedbd1cc538
        git checkout --detach FETCH_HEAD
        git submodule update --init --recursive --jobs 4 --depth=1 modules/waf modules/mavlink modules/DroneCAN/DSDL modules/DroneCAN/pydronecan modules/DroneCAN/dronecan_dsdlc modules/DroneCAN/libcanard modules/gtest modules/gsoap
        if [[ "$1" == copter ]]; then
            fix=/ws/drone/code/jetson-openvins-ego/sim/hover_sitl/ardupilot-4.6.3-liftoff.patch
            if [[ "${REVIEW_V2:-false}" == true ]]; then
                fix=/ws/drone/code/jetson-openvins-ego/sim/hover_sitl/patches/takeoff-v2.patch
                test "$(git hash-object libraries/SITL/SIM_Aircraft.cpp)" = 634334404bb6083d1c833ee23a1be8064f83bed3
            fi
            git apply --check "$fix"
            git apply "$fix"
            git diff --check
            git diff --stat
            if [[ "${REVIEW_V2:-false}" == true ]]; then
                new_blob=$(git hash-object libraries/SITL/SIM_Aircraft.cpp)
                echo "Applied V2 SIM_Aircraft.cpp blob $new_blob"
                [[ "$new_blob" == beb77b3* ]]
            fi
            sha256sum "$fix" > "$dest/liftoff-patch.sha256"
        fi
        python3 waf configure --board sitl --no-submodule-update --disable-tests
        python3 waf copter -j4 > /ap/build.log 2>&1 || { tail -100 /ap/build.log; exit 1; }
        tail -10 /ap/build.log
        cp build/sitl/bin/arducopter "$dest/"
        python3 modules/mavlink/pymavlink/tools/mavgen.py --lang=Python3 --wire-protocol=2.0 -o "$dest/sitl_mav.py" modules/mavlink/message_definitions/v1.0/ardupilotmega.xml
    )
    tar cf "/ws/.built/$1.tar" "$out"
    exit
fi
bash /ws/.github/hover-check/ros-deps.sh
source /opt/ros/noetic/setup.bash
if [[ "$1" == openvins ]]; then
    pkgs="ov_core;ov_init;ov_msckf"
else
    pkgs="quadrotor_msgs;plan_env;path_searching;bspline_opt;traj_utils;ego_planner;waypoint_generator"
    # Compatible x86-64 instructions across hosted runners. Omit bulky debug symbols.
    find ego-planner -name CMakeLists.txt -exec sed -i 's/-march=native/-march=x86-64/g;s/-Wall -g"/-Wall -g0"/g' {} +
fi
(
  cd "${1}_ws"
  catkin_make --build build_opencv42 -j3 -DCATKIN_DEVEL_PREFIX="$PWD/devel_opencv42" \
    -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 -DCMAKE_BUILD_TYPE=Release \
    -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -g0" \
    -DENABLE_ARUCO_TAGS=OFF -DDISABLE_MATPLOTLIB=ON -DCATKIN_WHITELIST_PACKAGES="$pkgs" \
    > /build.log 2>&1 || { grep -E -i 'error:|fatal|not found' /build.log | tail -25; tail -100 /build.log; exit 1; }
  tail -16 /build.log
)
tar cf "/ws/.built/$1.tar" "${1}_ws/devel_opencv42"
