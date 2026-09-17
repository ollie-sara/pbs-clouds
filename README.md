# Physically-Based Atmospheric Cloud Simulation & Volumetric Rendering

[![Unity](https://img.shields.io/badge/Unity-6000.0%2B-blue.svg)](https://unity.com/)
[![Render Pipeline](https://img.shields.io/badge/URP-Universal%20Render%20Pipeline-lightgrey.svg)](https://docs.unity3d.com/Packages/com.unity.render-pipelines.universal@latest)
[![Compute Shaders](https://img.shields.io/badge/Compute-HLSL%20DirectCompute-orange.svg)](https://docs.unity3d.com/Manual/class-ComputeShader.html)
[![Course](https://img.shields.io/badge/ETH%20Zürich-Physically%20Based%20Simulation-black.svg)](https://crl.ethz.ch/teaching/phys-sim-25/)

A real-time, GPU-accelerated atmospheric fluid dynamics and cloud thermodynamics simulation developed as the final project for the **Physically Based Simulation (HS25)** course at **ETH Zürich**.

This system solves the 3D Eulerian Navier-Stokes equations under the Boussinesq approximation alongside atmospheric thermodynamic equations for water vapor transport, condensation/evaporation phase transitions, and latent heat release. Clouds interact dynamically with complex 3D terrain to realistically produce convective updrafts and orographic lifting, rendered in real time using a volumetric raymarching optical model.

---

## Showcase

<div align="center">
  <img src="docs/images/results.gif" alt="Simulation results. Cloud formation over the Dolomites, sped up." width="100%" />
  <p><em>Cloud formation over the Dolomites, sped up.</em></p>
</div>

---

## Core Features

### 1. GPU-Accelerated Eulerian Fluid Dynamics
* **3D Grid Representation**: Cubic cell discretization dynamically scaled based on domain dimensions, executed entirely on the GPU via HLSL Compute Shaders (`CloudSimulator.compute`).
* **Semi-Lagrangian Advection**: Stable, unconditional advection for velocity components $(u, v, w)$ and scalar fields (temperature, vapor, condensed water).
* **Vorticity Confinement (Fedkiw et al.)**: Calculates the curl of the velocity field ($\vec{\omega} = \nabla \times \vec{u}$) and applies restorative rotational forces to counteract numerical dissipation, preserving billowing cloud heads and turbulent eddies.
* **Jacobi Pressure Projection**: Enforces the incompressibility condition ($\nabla \cdot \vec{u} = 0$) using an iterative GPU Jacobi solver across ping-pong 3D render textures.

### 2. Atmospheric Thermodynamics & Cloud Microphysics
* **Phase Changes & Equilibrium Adjustment**: Formulated based on the thermodynamic models of *Harris et al. (2003)* and *Bolton (1980)*:
  * Computes saturation mixing ratios ($q_s$) dynamically from ambient pressure and temperature.
  * Condensation occurs when water vapor ($q_v$) exceeds saturation, generating visible cloud water ($q_c$).
  * Evaporation occurs when unsaturated dry air mixes with existing cloud droplets.
* **Latent Heat Feedback**: Condensation releases latent heat of vaporization ($L_v$), warming the surrounding air parcel and generating thermal buoyancy that drives convective cumulus cloud growth.
* **Hydrostatic Environmental Stratification**: Models realistic atmospheric lapse rates and vertical density stratification, imposing natural ceiling limits on cloud development.

### 3. Terrain Interaction & Orographic Lifting
* **Voxelized Obstacle Baking**: Automatically discretizes arbitrary static scene meshes into a 3D obstacle volume texture (`ObstacleMap`) during initialization.
* **Orographic Lifting**: Inflowing boundary winds hit sloping mountain geometry, deflecting moist air upwards into colder, lower-pressure altitudes where condensation triggers cloud caps and leeward flow.
* **Surface Energy & Humidity Flux**: Samples customizable 2D ground temperature and humidity maps to inject heat and moisture into surface boundary air cells, driving localized thermal updrafts.

### 4. Real-Time Volumetric Raymarching
* **Screen-Space Post-Processing**: Full-screen raymarching pass integrated seamlessly into Unity's Universal Render Pipeline (URP).
* **Multiple Scattering Optical Model**:
  * Dual-lobed **Henyey-Greenstein** phase function to capture both forward silver linings and backward solar backscattering.
  * Light attenuation through participating media calculated via the **Beer-Lambert Law**.
  * Secondary shadow rays marched toward directional sun light for soft internal cloud self-shadowing.
* **Blue Noise Dithering**: Blue noise ray-offset jittering breaks up undersampling banding artifacts.
* **Depth-Buffer Occlusion**: Samples `_CameraDepthTexture` to ensure proper occlusion and depth sorting between volumetric clouds and opaque terrain meshes.

---

## Physical Formulation

### 1. Fluid Dynamics & Vorticity Confinement
The velocity field $\vec{u}$ evolves according to the incompressible Navier-Stokes momentum equations with external body forces:

$$\frac{\partial \vec{u}}{\partial t} + (\vec{u} \cdot \nabla)\vec{u} = -\frac{1}{\rho_0} \nabla p + \vec{f}_{\text{buoyancy}} + \vec{f}_{\text{vorticity}}$$

$$\nabla \cdot \vec{u} = 0$$

Numerical dissipation inherent in grid-based advection is counterbalanced by vorticity confinement:

$$\vec{\omega} = \nabla \times \vec{u}, \quad \vec{\eta} = \nabla |\vec{\omega}|, \quad \vec{N} = \frac{\vec{\eta}}{|\vec{\eta}|}, \quad \vec{f}_{\text{vorticity}} = \epsilon (\vec{N} \times \vec{\omega})$$

### 2. Buoyancy & Virtual Potential Temperature
Buoyancy acceleration $B$ accounts for temperature differentials and water droplet mass loading:

$$\theta_v = \theta (1 + 0.61 q_v)$$

$$B = g \left( \frac{\theta_v - \theta_{\text{env}}}{\theta_{\text{env}}} - q_c \cdot s_{\text{buoyancy}} \right)$$

where $\theta$ is potential temperature, $\theta_{\text{env}}(z) = T_{\text{ref}} + \gamma z$ is the stratified ambient potential temperature profile, and $q_c$ represents cloud water drag.

### 3. Thermodynamics & Phase Transitions
Atmospheric pressure varies with altitude under hydrostatic equilibrium:

$$P(z) = P_0 \left(1 - \frac{\Gamma z}{T_0}\right)^{\frac{g}{R_d \Gamma}}$$

Saturation vapor mixing ratio $q_s$ is given by the Bolton empirical approximation:

$$q_s(T_c, P) = \frac{380.16}{P} \exp\left( \frac{17.67 T_c}{T_c + 243.5} \right)$$

Phase changes transfer mass between water vapor ($q_v$) and cloud water ($q_c$), modifying potential temperature via latent heat release:

$$\Delta \theta = \frac{L_v \, \Delta q_c}{c_p \left(\frac{P}{P_0}\right)^{R_d / c_p}}$$

---

## Project Architecture

```
pbs-clouds/
├── Assets/
│   ├── Simulation/
│   │   ├── CloudSimulator.cs          # Orchestrates GPU simulation, buffers, and dispatch
│   │   ├── CloudSimulator.compute     # HLSL compute kernels: advection, pressure, thermodynamics
│   │   └── CloudScene2.unity          # Main playable simulation scene
│   ├── Rendering/
│   │   ├── CloudRenderer.cs           # URP post-processing render pass and material setup
│   │   ├── Clouds.shader              # Screen-space volumetric raymarcher with light scattering
│   │   └── BlueNoise.png              # Blue noise texture for temporal/spatial ray jittering
│   └── Mountain Scene/
│       ├── mountain_obj.blend         # 3D mountain obstacle geometry
│       ├── heightmap.png              # Terrain heightmap
│       ├── envmap.exr                 # Sky and environment lighting map
│       └── texture.png                # Terrain diffuse surface texture
├── docs/
│   └── images/                        # High-resolution simulation result renders
└── ProjectSettings/                   # Unity project configuration and input bindings
```

---

## Simulation Kernels Breakdown

| Kernel | Description |
| :--- | :--- |
| `InitializeSimulation` | Seeds initial background stratification, base vapor concentration, and zeroes initial velocity. |
| `ApplyBoundaryConditions` | Enforces no-slip terrain conditions, lateral periodic moisture boundaries, and ground surface heat/humidity flux. |
| `AdvectCenter` | Semi-Lagrangian advection for cell-centered scalar quantities ($\theta$, $q_v$, $q_c$). |
| `AdvectVelocity` | Semi-Lagrangian advection for staggered/collocated velocity vector field. |
| `ComputeVorticity` | Computes the local curl $\vec{\omega} = \nabla \times \vec{u}$ across the 3D velocity field. |
| `ComputeBuoyancy` | Evaluates thermal buoyancy from virtual potential temperature and cloud water loading. |
| `Accelerate` | Applies buoyancy and vorticity confinement forces to advance intermediate velocities. |
| `UpdateParameters` | Calculates saturation vapor pressure, condensation/evaporation rates, latent heat release, and obstacle masking. |
| `ComputeDivergence` | Computes velocity field divergence $\nabla \cdot \vec{u}^*$. |
| `SolvePressure` | Iterative Jacobi Poisson solver computing pressure $p$ to enforce incompressibility. |
| `AddPressureToVelocity` | Subtracts the pressure gradient ($\vec{u} = \vec{u}^* - \Delta t \nabla p$) to produce a divergence-free velocity field. |

---

## Key Configuration Parameters

All primary parameters can be tuned dynamically in the Unity Inspector on the `CloudSimulator` and `CloudRenderer` components:

### Simulation Settings (`CloudSimulator.cs`)
| Parameter | Default | Description |
| :--- | :--- | :--- |
| `resolutionY` | `128` | Vertical grid resolution. Horizontal resolution ($X, Z$) scales automatically to maintain cubic voxels. |
| `dt` | `0.07` | Simulation timestep per iteration. |
| `pressureIterations` | `40` | Number of Jacobi iterations for the pressure Poisson solver. |
| `referencePotentialTemperature` | `20.0` | Base atmospheric reference potential temperature (in °C). |
| `stratification` | `0.05` | Vertical lapse rate scaling ambient atmospheric stability with height. |
| `vorticityStrength` | `1.0` | Strength coefficient for vorticity confinement force. |
| `buoyancyScale` | `1.0` | Negative buoyancy multiplier for condensed cloud water weight. |
| `boundaryVelocity` | `(0, 0)` | Inflowing horizontal wind velocity $(u_x, u_z)$ driving orographic lifting across obstacles. |
| `floorTempBase` / `floorTempRange` | `293.15`, `10.0` | Base ground temperature and variation range driven by the temperature map. |
| `floorHumBase` / `floorHumRange` | `0.01`, `0.02` | Base ground humidity and injection range driven by the humidity map. |

### Volumetric Rendering Settings (`CloudRenderer.cs`)
| Parameter | Default | Description |
| :--- | :--- | :--- |
| `numStepsLight` | `8` | Number of raymarching steps along secondary rays toward the directional sun light. |
| `densityMultiplier` | `1.0` | Multiplier scaling the sampled cloud water density $Q_c$. |
| `lightAbsorptionThroughCloud` | `1.0` | Optical extinction coefficient through the cloud medium. |
| `lightAbsorptionTowardSun` | `1.0` | Shadow extinction coefficient along solar ray marches. |
| `forwardScattering` | `0.83` | Henyey-Greenstein forward-scattering asymmetry factor $g_1$. |
| `backScattering` | `0.30` | Henyey-Greenstein back-scattering asymmetry factor $g_2$. |
| `rayOffsetStrength` | Variable | Amplitude of blue noise ray offset jittering. |

---

## Getting Started

### Prerequisites
* **Unity 6 (6000.0+)** or compatible Unity LTS version.
* **Universal Render Pipeline (URP)** installed.
* **Git LFS** enabled (large assets like `.blend`, `.png`, and `.exr` files are tracked using Git LFS).

### Setup & Execution
1. **Clone the repository** (ensure Git LFS fetches all binary textures and meshes):
   ```bash
   git lfs install
   git clone https://github.com/ollie-sara/pbs-clouds.git
   ```
2. **Open the project** in the Unity Hub with Unity 6000.0+.
3. In the Unity Project window, navigate to and open:
   ```
   Assets/Simulation/CloudScene2.unity
   ```
4. Press **Play** in the Unity Editor to start the atmospheric simulation.
5. Inspect the `CloudSimulator` and `CloudRenderer` GameObjects in the scene hierarchy to interactively adjust wind, temperatures, vorticity, and lighting parameters in real time.

---

## References & Acknowledgments

* **Simulation of cloud dynamics on graphics hardware**:
  * Mark J. Harris, William V. Baxter III, Thorsten Scheuermann, Anselmo Lastra. *Simulation of cloud dynamics on graphics hardware*. Eurographics / ACM SIGGRAPH Workshop on Computer Graphics Hardware (2003).
  * Ronald Fedkiw, Jos Stam, Henrik Wann Jensen. *Visual Simulation of Smoke*. ACM SIGGRAPH (2001).
* **Volumetric Cloud Raymarching**:
  * Volumetric raymarching shader and post-processing integration adapted from [Sebastian Lague's open-source cloud renderer](https://github.com/SebLague/Clouds).
* **Academic Course**:
  * Developed for **Physically Based Simulation (HS25)** at **ETH Zürich**.
  * Project Authors: **Yagmur Yetkin**, **Oliver Saravanja** & **Cashen Adkins**.
