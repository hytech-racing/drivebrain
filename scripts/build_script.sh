#!/usr/bin/env sh
set -e

linkflags="-static"
for a in "$@"; do
  case "$a" in
    --test|--local) shouldTest=1; linkflags="" ;;  # --local kept as an alias for the sim workflow; dynamic, GStreamer has no static libs
    --clean) shouldClean=1 ;;
    --local-cache-only) localCacheOnly=1 ;;
    --jetson) jetson="-DJETSON=ON"; linkflags="" ;;
  esac
done

profile="rpi_profile"
build_folder="build-arm"
ARTIFACTORY_URL="${ARTIFACTORY_URL:-http://54.198.162.181:8082/artifactory/api/conan/conan}"

hootl=""
if [ "$shouldTest" = 1 ]; then
  profile="default"
  build_folder="build-native"
  hootl="-DHOOTL=ON"
  # gstreamer is required by comms and Ubuntu only ships it as shared libraries,
  # so the native/sim build cannot be fully static.
  linkflags=""
fi

if [ "$shouldClean" = 1 ]; then
rm -rf .venv
rm -rf cmake
fi

python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
if ! conan remote list | grep -q "^artifactory:"; then
  conan remote add artifactory "$ARTIFACTORY_URL" --force
  echo "If you don't know the password, ask in software chat"
  if [ -n "$ARTIFACTORY_TOKEN" ]; then
    conan remote login artifactory "$ARTIFACTORY_USERNAME" -p "$ARTIFACTORY_TOKEN"
  else
    conan remote login artifactory "${ARTIFACTORY_USERNAME:-user}"
  fi
fi
# let cmake infer this
unset CC
unset CXX
unset CMAKE_TOOLCHAIN_FILE

conan profile detect --force

if [ "$localCacheOnly" = 1 ]; then
    conan install . \
    --build=missing \
    --profile:build=default \
    --profile:host="$profile" \
    -of=cmake \
    --no-remote
else
conan install . \
  --build=missing \
  --profile:build=default \
  --profile:host="$profile" \
  -of=cmake
fi


mkdir -p "$build_folder"
cd "$build_folder"

. ../cmake/conanbuild.sh

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../cmake/conan_toolchain.cmake \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_EXE_LINKER_FLAGS="$linkflags" \
  $hootl \
  $jetson \
  --log-level=NOTICE

make -j$(nproc)

# run unit tests
if [ "$shouldTest" = 1 ]; then
  ctest --rerun-failed --output-on-failure
fi

cd ..
ln -sf "$build_folder"/compile_commands.json compile_commands.json
