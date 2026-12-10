#!/usr/bin/env bash
# Lance PX4 SITL + Gazebo avec le drone x500 dans le conteneur.
#   ./lancer_px4.sh            avec la fenêtre 3D de Gazebo
#   ./lancer_px4.sh --headless sans fenêtre (plus léger)
set -e
IMAGE=projet-drone-px4:v1.18.0
ARGS=(--rm -it --name px4-sitl --network host)
if [[ "$1" == "--headless" ]]; then
  ARGS+=(-e HEADLESS=1)
else
  xhost +local:docker >/dev/null 2>&1 || true
  ARGS+=(-e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
  [[ -e /dev/dri ]] && ARGS+=(--device /dev/dri)
fi
exec docker run "${ARGS[@]}" "$IMAGE" bash -c "make px4_sitl gz_x500"
