#!/bin/bash
set -e
echo "Installing flexiv_rdk"

# Use a specific version
GIT_TAG=v2.2

# Get install directory and number of parallel build jobs as script arguments
INSTALL_DIR=$1
NUM_JOBS=$2

# Clone source code with only 1 layer of history
if [ ! -d flexiv_rdk ] ; then
  git clone https://github.com/flexivrobotics/flexiv_rdk.git --depth 1 --branch $GIT_TAG
  cd flexiv_rdk
else
  cd flexiv_rdk
  # A shallow clone of an older release may only track its original tag.
  git fetch --depth 1 origin tag "$GIT_TAG"
  git checkout --detach "refs/tags/$GIT_TAG"
fi

# Save path to flexiv_rdk root
ROOT_DIR=$(pwd)

# Build and install flexiv_rdk's dependencies
cd thirdparty
bash build_and_install_dependencies.sh $INSTALL_DIR $NUM_JOBS

# Configure CMake
cd $ROOT_DIR
rm -rf build && mkdir build && cd build

# Configure CMake 
cmake .. -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH=$INSTALL_DIR \
        -DCMAKE_INSTALL_PREFIX=$INSTALL_DIR

# Build and install
cmake --build . --target install --config Release -j $NUM_JOBS

echo "Installed flexiv_rdk"
