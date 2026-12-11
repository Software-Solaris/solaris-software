FROM ubuntu:24.04
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    git \
    nano \
    bash-completion \
    clang-format \
    cppcheck \
    cmake \
    python3 \
    build-essential \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    libstdc++-arm-none-eabi-newlib \
    ninja-build \
    openssh-client \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

ARG USER_UID
ARG USER_GID

RUN userdel -r ubuntu && \
    groupadd -g ${USER_GID} solaris-devs &&\
    useradd -m -s /bin/bash -u ${USER_UID} -g ${USER_GID} solaris

USER solaris
WORKDIR /solaris-software

RUN echo 'source /solaris-software/.docker/setup-terminal.sh' >> /home/solaris/.bashrc
