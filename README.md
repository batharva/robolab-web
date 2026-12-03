# RoboLab Web

**An interactive, browser-based studio for robot modelling, kinematics, dynamics, trajectory planning, and simulation.**

[![Live Demo](https://img.shields.io/badge/Live_Demo-Launch_RoboLab-blue?style=for-the-badge)](https://batharva.github.io/robolab-web/)
![Platform](https://img.shields.io/badge/Platform-Web_Browser-green?style=for-the-badge)
![JavaScript](https://img.shields.io/badge/JavaScript-Client--Side-yellow?style=for-the-badge)
![Three.js](https://img.shields.io/badge/3D-Three.js-black?style=for-the-badge)

**[Open the live application](https://batharva.github.io/robolab-web/)**

---

## Overview

RoboLab Web brings the core mathematics of robot manipulation into the browser. Build a manipulator, edit its Denavit–Hartenberg (DH) parameters, solve forward and inverse kinematics, analyse Jacobians, simulate dynamics, plan trajectories, and explore the reachable workspace, all with interactive 3D graphics and plots.

The app runs entirely on the client side. There is no backend, account, or API key, and it can be hosted as a static site on GitHub Pages.

It is intended for **education, numerical experimentation, and robotics analysis**. It is not suitable for safety-critical control of physical robots.

---

## Features

### Robot Builder
- Create manipulators with 1–12 revolute or prismatic joints.
- Edit DH parameters, joint limits, mass, centre of mass, and inertia.
- Add, remove, duplicate, and rename joints.
- Start from four built-in example robots.
- Save and restore configurations using browser storage.

### Denavit–Hartenberg Parameters
- Interactive classical DH table.
- Per-link and cumulative homogeneous transformation matrices.
- 3D visualisation of link coordinate frames.
- CSV export of DH parameters.

The classical DH link transformation is:

$$
{}^{i-1}T_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)
$$

### Forward Kinematics
- End-effector position and orientation.
- Full 4 × 4 homogeneous transformation and its 3 × 3 rotation matrix.
- ZYX Euler angles.
- Rotation-matrix orthonormality check.
- Step-by-step calculation view, with comparison against analytical reference solutions.

### Inverse Kinematics
- Position-only and full-pose solving.
- Damped least-squares numerical solver with adaptive damping, joint-limit handling, and multi-start.
- Analytical two-link planar solver with elbow-up and elbow-down solutions.
- Animated motion toward the solution.
- Click-to-set targets in the 3D viewport.
- Clear reporting of convergence failures and unreachable targets.

### Jacobian Analysis
- Geometric Jacobian in the base frame.
- Singular values, condition number, manipulability, and singularity detection.
- Finite-difference validation of the Jacobian.
- Joint-to-end-effector velocity mapping and damped inverse-velocity kinematics.

### Trajectory Planning
- Cubic and quintic joint-space trajectories with configurable position, velocity, and acceleration boundary conditions.
- Cartesian straight-line trajectories solved with inverse kinematics.
- Joint-limit warnings and failed-sample reporting.
- Playback with scrubbing, looping, and adjustable speed.
- End-effector path, motion trails, and position/velocity/acceleration plots.

### Robot Dynamics
Analyse the manipulator equation of motion:

$$
\tau = M(q)\,\ddot{q} + C(q,\dot{q})\,\dot{q} + g(q)
$$

- Mass matrix $M(q)$, Coriolis and centrifugal terms, and gravity torques.
- Breakdown of individual torque contributions.
- Forward-dynamics simulation using fourth-order Runge–Kutta (RK4).
- Torque plots along trajectories.

### Workspace Analysis
- Random configuration sampling (cancellable).
- Interactive 3D point cloud with selectable colour modes.
- Workspace bounds and bounding box.
- XY, XZ, and YZ projections.

### Interactive Graphs
- Joint position, velocity, acceleration, and torque.
- End-effector X, Y, Z coordinates and path projections.
- IK error history and workspace projections.
- Zoom, pan, hover inspection, legend toggling, and CSV export.

### Learning Tools
- Guided application tour.
- Five worked examples and forward/inverse-kinematics exercises.
- Robotics concept pages, DH diagrams, and an interactive glossary.
- In-browser mathematical self-tests.

### Projects and Export
- Save and open projects as JSON, with validation of imported data.
- Automatic restoration of the previous session.
- CSV export of graph and calculation data.
- Printable HTML reports.

---

## Getting Started

### Use the live application

Open **[batharva.github.io/robolab-web](https://batharva.github.io/robolab-web/)**. No installation is required.

### Run locally

```bash
git clone https://github.com/batharva/robolab-web.git
cd robolab-web
```

Then open `index.html` in a modern web browser.

> Three.js is loaded from a CDN, so an internet connection is needed for the 3D view.

### Deploy on GitHub Pages

1. Push `index.html` and the other project files to your repository.
2. Go to **Settings → Pages**.
3. Under **Build and deployment**, choose **Deploy from a branch**.
4. Select the `main` branch and the `/ (root)` folder, then click **Save**.
5. Wait for deployment, then open your GitHub Pages URL.

---

## Conventions

| Item | Convention |
|---|---|
| Internal length unit | Metres |
| Internal angle unit | Radians |
| DH table and UI angles | Degrees |
| World frame | Z-up |
| DH convention | Classical DH (modified DH is not implemented) |
| Euler angles | ZYX, with $R = R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})$ |

---

## Mathematical Methods

| Concept | Used for |
|---|---|
| Homogeneous transformations | Link poses and end-effector position |
| Rotation matrices | 3D orientation |
| Forward kinematics | Joint coordinates → end-effector pose |
| Inverse kinematics | Desired pose → joint coordinates |
| Geometric Jacobian | Joint and end-effector velocity relationships |
| Singular-value analysis | Singularity and manipulability assessment |
| Cubic and quintic polynomials | Smooth trajectory generation |
| Mass matrix and gravity vector | Robot dynamics |
| Christoffel symbols | Coriolis and centrifugal terms |
| RK4 integration | Forward-dynamics simulation |

---

## Testing and Validation

Automated tests, worked examples, and independent numerical checks cover:

- DH transformation identities.
- Rotation-matrix orthonormality and determinant.
- Forward kinematics against analytical solutions.
- Analytical and numerical inverse kinematics.
- Jacobians against finite differences.
- Cubic and quintic trajectory boundary conditions.
- Mass matrix, Coriolis terms, and gravity torques.
- Forward/inverse-dynamics consistency.
- Energy conservation in torque-free simulation.
- Rejection of invalid project data and project save/load round trips.
- Application modes and robot-scene transformations.

### Running the tests

**In the browser:** open RoboLab Web and choose **Results & Export → Run self-tests**.

**With Node.js:**

```bash
node tests/run_selftests.js
```

**Independent NumPy verification:**

```bash
python3 tests/reference_check.py
```

See [`TESTING.md`](TESTING.md) for detailed results and known testing limitations.

---

## Technology Stack

| Technology | Purpose |
|---|---|
| HTML5 / CSS3 | Interface structure and styling |
| JavaScript | Robotics calculations and application logic |
| Three.js | Interactive 3D visualisation |
| GitHub Pages | Static hosting |
| Node.js | Automated JavaScript tests (development only) |
| Python / NumPy | Source generation and independent numerical verification (development only) |

**Architecture:** a client-side web application. Normal deployment needs no backend and no build step; `build.py` is only a development-time helper.

---

## Project Structure

```text
robolab-web/
├── index.html              # Deployable browser application
├── README.md               # Project documentation
├── TESTING.md              # Testing and validation details
├── build.py                # Development-time source builder
├── style.css               # Application styling
├── body.html               # Application interface markup
├── src/
│   ├── core.js             # Robotics mathematics engine
│   └── app_*.js            # Application modules
└── tests/
    ├── run_selftests.js    # Automated JavaScript tests
    └── reference_check.py  # Independent NumPy checks
```

---

## Limitations

- Only classical DH parameters are supported.
- Example robots are simplified educational models, and default mass and inertia values are estimates.
- Dynamics exclude friction, actuator dynamics, contact forces, and joint-limit enforcement during simulation.
- Numerical inverse kinematics can fail near singularities, joint limits, or local minima.
- Cartesian trajectory velocity and acceleration are estimated by finite differences.
- Workspace sampling estimates reachability; it does not prove the exact boundary, and it does not check self-collision or orientation reachability.
- Automated tests do not replace manual testing of WebGL rendering, touch input, mobile layouts, or accessibility.

---

## Project Goals

- Make robotics mathematics easier to understand through interactive visualisation.
- Provide browser-based tools for studying kinematics and dynamics without specialised desktop software.
- Connect equations to numerical results and 3D motion.
- Give transparent calculation output and meaningful failure reporting.

---

## Roadmap

Planned or possible future work (not yet implemented):

- Modified DH convention.
- More industrial robot models.
- URDF import and export.
- Collision detection and avoidance.
- Trajectory optimisation.
- Friction and actuator dynamics.
- Additional inverse-kinematics algorithms.
- Better mobile visualisation and accessibility.

---

## Author

**Atharva Bhosale** — Mechanical Engineering student interested in robotics, simulation, and software development.

- GitHub: [@batharva](https://github.com/batharva)
- Repository: [batharva/robolab-web](https://github.com/batharva/robolab-web)
- Live demo: [RoboLab Web](https://batharva.github.io/robolab-web/)

---

## License

No license has been specified yet. Until a `LICENSE` file is added to the repository, others have no explicit permission to use, modify, or distribute this project.
