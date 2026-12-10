# A model-free approach to control barrier functions for higher-order systems

## Description

This repository contains the MATLAB code that accompanies the paper
**A model-free approach to control barrier functions for higher-order systems**, 2026, [ArXiv link](https://arxiv.org/abs/2606.04790).
**Authors:** Lukas Lanza, Johannes Köhler, Dario Dennstädt, Thomas Berger, Karl Worthmann


## Prerequisites

- [MATLAB](https://de.mathworks.com/products/matlab.html)  
- [Robotics System Toolbox](https://uk.mathworks.com/products/robotics.html)  

## Usage

- `setup.m` loads the robot dynamics, designs initial and final configuration and makes the corresponding plot
- `main.m` runs simulations and specifies hyperparameters. In addition to the proposed controller, a standard funnel controller and prescribed performance controller are simulated.
- `analyze_results.m` generates plots and extracts quantitative metrics
 
![Initial and final configuration of robot](plots/kinova_gen3_trim.png)
