A 2D physics-based simulator for multi-agent environments with raycasting-based vision.

## Overview

This project provides a lightweight simulation environment where agents can move around in a 2D world, interact with obstacles, and perceive their surroundings through ray-based vision. The simulator is built on top of [Box2D](https://box2d.org/) for physics simulation and includes support for sensor noise, state estimation, and collision detection.

## Features

- **Multi-agent simulation** — Support for multiple agents moving independently in a shared environment
- **Raycasting vision** — Agents perceive the world through ray traces for realistic line-of-sight sensing
- **Physics-based movement** — Realistic agent dynamics using Box2D physics engine
- **Sensor noise** — Optional noise models for vision and other sensors
- **State estimation** — Kalman filtering for state tracking and uncertainty estimation
- **Occupancy grids** — Built-in support for grid-based environment representations
- **Collision detection** — Automatic obstacle and agent-agent collision handling

## Architecture

The simulator consists of two main components:

- **C++ Core** (`src/`) — High-performance physics and simulation logic
- **Python Bindings** — pybind11-based Python interface for easy interaction and scripting

### Key Components

- `agent.cpp` — Agent entity and behavior
- `raycast.cpp` — Ray-based vision sensing
- `world.cpp` — Main simulation world
- `kalman_filter.cpp` — State estimation with Kalman filtering
- `collision.cpp` — Collision detection and response
- `occupancy.cpp` — Occupancy grid management
- `sensor_noise.cpp` — Sensor noise modeling

## Dependencies

- **Box2D** — 2D physics engine
- **Eigen** — Linear algebra library
- **pybind11** — Python bindings
