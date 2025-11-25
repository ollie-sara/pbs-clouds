# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-src"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-build"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/tmp"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/src/libigl-populate-stamp"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/src"
  "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/src/libigl-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/src/libigl-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/mnt/d/Dev/pbs-clouds/build/_deps/libigl-subbuild/libigl-populate-prefix/src/libigl-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
