#!/usr/bin/env bash
# Compile le firmware du Crazyflie 2.1+ avec notre contrôleur, dans le conteneur officiel de
# Bitcraze (aucune chaîne de compilation ARM à installer). Résultat : app_cascade/build/cf2.bin
set -euo pipefail
cd "$(dirname "$0")"
FW_TAG=2026.08
if [[ ! -d crazyflie-firmware ]]; then
  git clone --depth 1 --branch "$FW_TAG" --recursive --shallow-submodules \
      https://github.com/bitcraze/crazyflie-firmware.git crazyflie-firmware
fi
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD":/module -w /module/app_cascade \
    bitcraze/builder bash -c "make -j$(nproc)"
ls -l app_cascade/build/cf2.bin
