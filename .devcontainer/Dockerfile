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
RUN apt-get clean
