# Multi-Robot Pursuit in Unknown Mazes

Simulation code and data for the paper:
"[Your Paper Title]"

## Requirements
pip3 install numpy matplotlib scipy pandas

## Reproduce all results
cd paper_experiments
python3 run_all_experiments.py --exp 3   # runs 360 trials (~4 min)
python3 run_all_experiments.py --exp 4   # generates figures
python3 reviewer_experiments.py          # EFTP comparison + boxplot

## Physical robot deployment (ROS2 Jazzy)
See src/ for full ROS2 node implementations.
