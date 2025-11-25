# Physically-based Simulation in Computer Graphics HS2025 - Course Exercises

## Installation

The provided instructions are for building on Linux. If you are using MacOS or Windows, we recommend running Ubuntu in [VirtualBox](https://ubuntu.com/tutorials/how-to-run-ubuntu-desktop-on-a-virtual-machine-using-virtualbox#1-overview) (or another virtual machine you're already using).

### Dependencies

On Ubuntu, install the following packages:

```
sudo apt-get install build-essential libx11-dev mesa-common-dev libgl1-mesa-dev libglu1-mesa-dev libxrandr-dev libxi-dev libxmu-dev libblas-dev libxinerama-dev libxcursor-dev git cmake gdb ca-certificates libeigen3-dev
```

On other Linux distributions, you may also need `gcc` and other basic development tools if they are not included in the default installation. 

### The Exercise Repository

This repository will be updated each week with the new assignment, along with the solution to the previous week's assignment. We recommend creating a private [fork](https://docs.gitlab.com/ee/gitlab-basics/fork-project.html) of this repository such that you can store your code using Git. For this you need to have an active [gitlab@ETH](https://gitlab.ethz.ch/) account.

Once you have forked the repository, clone the code to your machine.
```
git clone https://gitlab.ethz.ch/'{your_username}'/pbs25.git
```
Clone submodules (polyscope and dependencies) using:
```
git submodule update --init --recursive
```

Next, set up the build folder:
```
cd pbs25
mkdir build
cd build
cmake ..
```
Compile and run the executable using the command line:
```
make -j8 && ./1_mass_spring/1_mass_spring
```
Or use your favorite IDE.

### Update Your Forked Repository

To update your forked repository, check this page: [how-do-i-update-a-github-forked-repository](https://stackoverflow.com/questions/7244321/how-do-i-update-a-github-forked-repository)

Add our repository as a remote to your own:
```
git remote add upstream https://gitlab.ethz.ch/lnumerow/pbs25.git
```
Then, fetch updates from it:
```
git fetch upstream
```
Lastly, move to your `master` branch and merge updates into yours:
```
git checkout master
git merge upstream/master
```
Remember to run `cmake` again after updating!