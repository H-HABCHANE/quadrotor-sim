# PX4 SITL + Gazebo Harmonic sur Ubuntu 24.04 (version supportée par PX4),
# pour pouvoir l'utiliser depuis un système plus récent sans rien installer dessus.
FROM ubuntu:24.04

ARG PX4_VERSION=v1.18.0
ENV DEBIAN_FRONTEND=noninteractive TZ=Europe/Paris LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo git ca-certificates lsb-release wget curl gnupg tzdata python3 python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch ${PX4_VERSION} --recursive --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git /px4

# script officiel : chaîne de compilation + Gazebo Harmonic (sans la chaîne NuttX des cartes réelles)
RUN bash /px4/Tools/setup/ubuntu.sh --no-nuttx && rm -rf /var/lib/apt/lists/*

WORKDIR /px4
# compilation à l'avance, pour que le lancement soit immédiat
# (seulement « make px4_sitl » : avec la cible gz_x500, PX4 démarre et l'étape ne se termine jamais)
RUN make px4_sitl

EXPOSE 14540/udp 14550/udp
CMD ["bash"]
