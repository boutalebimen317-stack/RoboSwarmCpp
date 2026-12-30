# RoboSwarmCpp

![RoboSwarmCpp - Multi-Robot Swarm Simulation](roboswarm-banner.png)

## Simulation Demo

![RoboSwarmCpp swarm simulation demo](roboswarm-demo.gif)

## Multi-Robot Swarm Simulation in C++17

RoboSwarmCpp is a lightweight swarm robotics simulation developed in C++17. The project explores how multiple robots can coordinate their movement through simple local interaction rules, without relying on a centralized controller.

It combines a C++ simulation engine, swarm behavior models, performance metrics, CSV data export, and an interactive browser-based visualizer.

## Overview

The simulation models a group of autonomous robots moving inside a shared environment containing obstacles and boundaries.

Each robot adjusts its movement based on nearby robots and environmental constraints. These local interactions allow the swarm to maintain coordinated movement while avoiding collisions and obstacles.

## Features

- Multi-robot swarm simulation
- Separation, alignment, and cohesion behaviors
- Obstacle avoidance
- Boundary protection
- Robot movement simulation using C++17
- CSV export for simulation data
- Swarm performance metrics
- Interactive HTML Canvas visualizer
- Playback controls for analyzing robot movement
- Lightweight implementation without external graphics frameworks

## Simulation Configuration

| Parameter | Value |
| --- | ---: |
| Number of Robots | 20 |
| Simulation Steps | 500 |
| World Dimensions | 100 × 100 |
| Number of Obstacles | 3 |
| Time Step | 0.1 |
| Programming Language | C++17 |

## Swarm Behaviors

### Separation

Robots maintain a minimum distance from nearby robots to reduce collisions and overcrowding.

### Alignment

Robots adjust their movement direction based on the behavior of surrounding robots.

### Cohesion

Robots move toward nearby swarm members to maintain group coordination.

### Obstacle Avoidance

Robots modify their movement when approaching obstacles in the environment.

### Boundary Protection

Robots remain inside the simulation area by adjusting their movement near world boundaries.

These behaviors are based on local interactions rather than a centralized decision-making system.

## Performance Metrics

The simulation records several metrics to evaluate swarm behavior:

| Metric | Description |
| --- | --- |
| Minimum Distance | Smallest distance between robots |
| Average Nearest-Neighbor Distance | Average distance to each robot's nearest neighbor |
| Close Pairs | Number of robot pairs within a defined proximity threshold |
| Average Speed | Mean movement speed across the swarm |
| Execution Time | Time required to run the simulation |

These measurements help analyze swarm density, movement, and coordination throughout the simulation.

## Project Structure

```text
RoboSwarmCpp/
├── .vscode/
├── include/
├── src/
│   ├── main.cpp
│   ├── main_backup.cpp
│   └── main_backup_cohesion.cpp
├── results/
│   ├── swarm_data.csv
│   └── swarm_metrics.csv
├── visualizer.html
├── RoboSwarmCpp.exe
├── test_cpp.exe
└── README.md
```

## Requirements

- C++17 compatible compiler
- GCC / MinGW
- Python 3
- Modern web browser

## Build

Compile the simulation using g++:

```bash
g++ -std=c++17 -O2 -Wall -Wextra src/main.cpp -o RoboSwarmCpp.exe
```

## Run the Simulation

From the project directory:

```powershell
.\RoboSwarmCpp.exe
```

The simulation generates its output files inside the `results/` directory.

## Data Output

### swarm_data.csv

Contains robot position data recorded throughout the simulation.

### swarm_metrics.csv

Contains performance measurements for each simulation step.

These files can be used for visualization, analysis, and future experimentation.

## Visualization

RoboSwarmCpp includes a browser-based visualizer built with HTML, CSS, JavaScript, and Canvas.

To launch it locally, start a Python HTTP server from the project directory:

```powershell
py -m http.server 8000
```

Then open:

[http://localhost:8000/visualizer.html](http://localhost:8000/visualizer.html)

The visualizer provides:

- Animated robot movement
- Environment and obstacle visualization
- Simulation playback controls
- Timeline navigation
- Swarm performance metrics
- Coordination and proximity indicators

## Project Objective

The objective of RoboSwarmCpp is to explore swarm robotics concepts through a lightweight and understandable simulation.

The project focuses on autonomous behavior, decentralized coordination, and performance analysis while keeping the implementation maintainable and easy to extend.

This project is a practical way for me to explore multi-robot coordination, local behavior rules, and simulation performance.

I plan to keep improving the simulation and use the results to better understand how swarm behavior emerges from individual robot interactions.

## Technologies

- C++17
- HTML5 Canvas
- CSS
- JavaScript
- CSV
- GCC / MinGW

---

**RoboSwarmCpp — Exploring decentralized coordination through swarm robotics.**
