# slam_system_bringup Unit Design

This document describes the unit design for the `slam_system_bringup` package.

## Purpose
- Launches all core nodes for the simulated perception and navigation stack
- Loads parameters from each package's config
- Optionally starts RViz with a preconfigured view

## Main Launch File
- `bringup.launch.py`: Launches all nodes and sets up the system

## Flowchart
See `unit_design_flowchart.md` for a visual overview of the launch process.
