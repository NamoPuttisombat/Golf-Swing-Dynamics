#Golf Swing Dynamics

##Project Overview
This project investigates the dynamics of a motor-driven, single-plane golf swing - specifically focusing on a random point during the down swing. This is done through rigid-body mathematical modeling, SolidWorks CAD modeling, and Python simulations.

The objective is to analyze the motion of the rotating assembly from its initial angular position to the intended impact position, evaluating both angular and linear kinematics. Additionally, energy transfer and motor power requirements are evaluated as well.

##Methodology
1. Design and assembled golf swing mechanism in SolidWorks
2. Extraction of mass properties and rotational moment of inertia using SolidWorks and hand calculations
3. Derivation of the governing equations of motion using rigid-body dynamics
4. Numerical simulation of the golf swing done in Python
5. Linear Kinematic analysis of the center of mass (Point G) and the representative striking point of the clubhead (Point B).
6. Energy and motor power analysis
7. Visualization through graphs and animation from Python

##Model Assumptions
- Single-plane rotational motion about a fixed axis
- Rigid-body behavior of the rotating assembly
- Initial angular displacement of 59.3923 degrees (selected randomly to represent the downswing)
- Initially stationary rotating assembly
- Negligible friction and aerodynamic resistance
- Analysis ends at the impact position; excludes ball collision dynamic and follow through of golf club

##Repository Contents
- 'code/' - Python simulation source code within the Dynamics_Final_Project folder
- 'figures/' - Numerical results and simulation graph from source code
- 'animation/' - Animated visualization of the golf swing
- 'CAD/' - CAD files of each individual part and the assembly file as well; STEP file included for non SolidWorks users
- 'requirements.txt' - a list of required libraries for Python to use source code

##Running the Simulation
Install the required Python libraries:

```bash
pip install -r requirements.txt
```

Run the Python simulation from the code directory:

```bash
python Golf_Swing_Simulation.py
```
##Key Results
| Parameter | Result |
|---|---:|
| Initial angular displacement | 59.3923 degrees |
| Initial kinetic energy | 0 J |
| Final kinetic energy | 295.8316 J |
| Total motor work | 292.8323 J |
| Peak motor power | 8801.7257 W |
| Average motor power | 4413.6766 W |
| Maximum numerical energy balance error | 3.6721e-11 J |

##Comprehensive Report
The comprehensive report included provides discussion and analysis of the CAD design, mathematical derivations, python simulations results, and details the methods used.

##Software Used
- SolidWorks 2026
- Python
- Eclipse with PyDev
- NumPy
- SciPy
- Matplotlib
- Pillow

##Academic Context
Final Project - Dynamics
New York University (NYU)
