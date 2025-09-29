FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update 
RUN apt-get install -f --fix-broken -y --no-install-recommends apt-utils 
RUN apt-get install -f --fix-broken -y --no-install-recommends build-essential
RUN apt-get install -f --fix-broken -y --no-install-recommends libx11-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends mesa-common-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libgl1-mesa-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libglu1-mesa-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libxrandr-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libxi-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libxmu-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libblas-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libxinerama-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends libxcursor-dev
RUN apt-get install -f --fix-broken -y --no-install-recommends cmake
RUN apt-get install -f --fix-broken -y --no-install-recommends git
RUN apt-get install -f --fix-broken -y --no-install-recommends gdb
RUN apt-get install -f --fix-broken -y --no-install-recommends ca-certificates
RUN apt-get install -f --fix-broken -y --no-install-recommends libeigen3-dev

RUN apt remove --purge --auto-remove -y cmake
RUN apt install -y ca-certificates gpg wget
RUN test -f /usr/share/doc/kitware-archive-keyring/copyright || wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null | gpg --dearmor - | tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null
RUN echo 'deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ jammy main' | tee /etc/apt/sources.list.d/kitware.list >/dev/null
RUN apt update
RUN test -f /usr/share/doc/kitware-archive-keyring/copyright || rm /usr/share/keyrings/kitware-archive-keyring.gpg
RUN apt install -y kitware-archive-keyring
RUN apt update
RUN apt install -y cmake