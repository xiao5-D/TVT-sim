## project name
Tractor-Semitrailer Collision Avoidance Simulation

## Description
This repository contains the supplementary MATLAB and Simulink codes for the paper:
Closed-Form Mode-Switching Avoidance Control With Dual Safety Regions for Multiple Tractor-Semitrailer Vehicles

The implementation includes:
- Kinematic model of the tractor-semitrailer
- Proposed obstacle avoidance controller
- Collision avoidance simulation
- Result visualization and plotting scripts

## Environment & Dependencies
- MATLAB Version: R2020b 
- Required Toolboxes:
  - Simulink
  
## File Structure
├── run_truck_sim_all.m              % Main script for collision avoidance simulation
├── plot_truck_trajectories.m        % Script for plotting motion trajectories
├── plot_truck_comparison.m          % Comparison plot: single-region APF, dual-region APF and the proposed method
├── truck_simulink_APF_single.slx    % Simulink model for single-region APF
├── truck_simulink_APF_dual.slx      % Simulink model for dual-region APF
├── truck_simulink.slx               % Simulink model for the proposed method
└── figures/                         % Folder for simulation output figures

## How to Run
1. Clone or download this repository to your local machine
2. Open MATLAB and set the working directory to this folder
3. Run "run_truck_sim_all.m" directly
4. After simulation finishes, run "plot_truck_comparison.m" to generate figures

## Simulation Results
Trajectories, control inputs and safety performance of the tractor-semitrailer under different obstacle avoidance strategies can be visualized.

