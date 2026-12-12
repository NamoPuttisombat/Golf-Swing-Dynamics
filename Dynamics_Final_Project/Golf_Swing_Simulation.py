'''
Created on Dec 12, 2026

@author: krinp
'''
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
from matplotlib.animation import FuncAnimation
print("All libraries imported successfully!")

# 1: System Parameters

# Physical Properties (SI)
m = 1.15551
g = 9.81
I_O = 0.609483337
I_G = 0.273709960

# Geometric Properties
L_G = 0.539058
L_B = 1.320012
beta = 0.0  #angular offset assumed 0

#Initial and Final Conditions
theta_0 = np.deg2rad(59.39228681)
theta_f = 0.0
omega_0 = 0.0

#Target Clubhead Speed
v_target_mph = 92
v_target = v_target_mph * 0.44704
omega_target = -v_target / L_B

#Gravitational torque coefficient
K_g = m * g * L_G

#Display Results
print("\n1: SYSTEM PARAMETERS")
print(f"Mass: {m:.5f} kg")
print(f"Moment of inertia: {I_O:.6f} kg m^2")
print(f"Initial angle: {np.rad2deg(theta_0):.4f} deg")
print(f"Initial angle: {theta_0:.6f} rad")
print(f"Target clubhead speed: {v_target:.4f} m/s")
print(f"Target angular velocity: {omega_target:.4f} rad/s")
print(f"Gravity coefficient: {K_g:.4f} N m")

#2: Motor Torque Calculation

#Initial and Final KE (J)
T_initial = 0.5 * I_O * omega_0**2
T_final = 0.5 * I_O * omega_target**2

#Initial and Final PE (J)
V_initial = K_g * (1 - np.cos(theta_0))
V_final = K_g * (1 - np.cos(theta_f))

#Required Motor Work (J)
W_motor = (T_final + V_final) - (T_initial + V_initial)

#Required Constant Motor Torque (N m)
tau_m = W_motor / (theta_f - theta_0)

#Display Results
print("\n2: MOTOR TORQUE CALCULATION")
print(f"Initial kinetic energy: {T_initial:.4f} J")
print(f"Final kinetic energy: {T_final:.4f} J")
print(f"Initial potential energy: {V_initial:.4f} J")
print(f"Final potential energy: {V_final:.4f} J")
print(f"Required motor work: {W_motor:.4f} J")
print(f"Required motor torque: {tau_m:.4f} N m")

#3: Governing Equation of Motion
def equation_of_motion(t, state):
    
    theta, omega = state
    
    #Angular Acceleration
    alpha = (tau_m - K_g * np.sin(theta))/I_O
    
    return [omega, alpha]

#Initial State
initial_state = [theta_0, omega_0]

#Calculate Initial Angular Acceleration
alpha_initial = equation_of_motion(0, initial_state)[1]

#Display Results
print("\n3: GOVERNING EQUATION OF MOTION")
print(f"Initial angular acceleration: {alpha_initial:.4f} rad/s^2")

#4: Numerical Integration

#Define Impact Stopping Condition
def impact_event(t, state):
    return state[0] - theta_f

impact_event.terminal = True
impact_event.direction = -1

#Solve the Governing Diff Eq
solution = solve_ivp(
    equation_of_motion,
    (0, 1),
    initial_state,
    events=impact_event,
    dense_output=True,
    max_step=0.001,
    rtol=1e-10,
    atol=1e-12)

#Check that the Impact Position was Reached
if len(solution.t_events[0]) == 0:
    raise RuntimeError("Impact position was not reached.")

#Extract Impact Time
t_impact = solution.t_events[0][0]

#Generate 1000 Time Points
t = np.linspace(0, t_impact, 1000)

#Extract Angular Displacement and Velocity
theta, omega = solution.sol(t)

#Calculate Angular Acceleration
alpha = (tau_m - K_g * np.sin(theta)) / I_O

#Calculate Clubhead Impact Speed
v_impact = L_B * abs(omega[-1])
v_impact_mph = v_impact / 0.44704

#Display Results
print("\n4: NUMERICAL INTEGRATION")
print(f"Swing duration: {t_impact:.6f} s")
print(f"Final angle: {np.rad2deg(theta[-1]):.4f} deg")
print(f"Final angular velocity: {omega[-1]:.4f} rad/s")
print(f"Final angular acceleration: {alpha[-1]:.4f} rad/s^2")
print(f"Clubhead impact speed: {v_impact:.4f} m/s")
print(f"Clubhead impact speed: {v_impact_mph:.4f} mph")

#5: Angular Kinematics

#Angular Displacement vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, np.rad2deg(theta), color="blue")
plt.xlabel("Time (s)")
plt.ylabel("Angular Displacement (deg)")
plt.title("Angular Displacement vs Time")
plt.grid(True)
plt.tight_layout()

# Angular Velocity vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, omega, color="red")
plt.xlabel("Time (s)")
plt.ylabel("Angular Velocity (rad/s)")
plt.title("Angular Velocity vs Time")
plt.grid(True)
plt.tight_layout()

# Angular Acceleration vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, alpha, color="green")
plt.xlabel("Time (s)")
plt.ylabel("Angular Acceleration (rad/s^2)")
plt.title("Angular Acceleration vs Time")
plt.grid(True)
plt.tight_layout()

#6: Linear Kinematics of G and B

#Position of Point G (m)
y_G = -L_G * np.cos(theta)
z_G = - L_G * np.sin(theta)

#Position of Point B (m)
y_B = -L_B * np.cos(theta)
z_B = -L_B * np.sin(theta)

#Velocity Components of Point G (m/s)
vy_G = L_G * omega * np.sin(theta)
vz_G = -L_G * omega * np.cos(theta)

#Velocity Components of Point B (m/s)
vy_B = L_B * omega * np.sin(theta + beta)
vz_B = -L_B * omega * np.cos(theta + beta)

#Velocity Magnitudes (m/s)
v_G = L_G * abs(omega)
v_B = L_B * abs(omega)

#Tangential Acceleration
at_G = L_G * abs(alpha)
at_B = L_B * abs(alpha)

#Normal Acceleration (m/s^2)
an_G = L_G * omega**2
an_B = L_B * omega**2

#Total Acceleration (m/s^2)
a_G = np.sqrt(at_G**2 + an_G**2)
a_B = np.sqrt(at_B**2 + an_B**2)

#Acceleration Components of Point G (m/s^2)
ay_G = L_G * (alpha * np.sin(theta)
              + omega**2 * np.cos(theta))
az_G = L_G * (-alpha * np.cos(theta)
              + omega**2 * np.sin(theta))

#Acceleration Components of POint B (m/s^2)
ay_B = L_B * (alpha * np.sin(theta + beta)
              + omega**2 * np.cos(theta + beta))
az_B = L_B * (-alpha * np.cos(theta + beta)
              + omega**2 * np.sin(theta+beta))

#Display Results
print("\n6: Linear Kinematics")

print("\nPoint G at Impact")
print(f"Velocity: {v_G[-1]:.4f} m/s")
print(f"Tangential Acceleration: {at_G[-1]:.4f} m/s^2")
print(f"Normal Acceleration: {an_G[-1]:.4f} m/s^2")
print(f"Total Acceleration: {a_G[-1]:.4f} m/s^2")

print("\nPoint B at Impact")
print(f"Velocity: {v_B[-1]:.4f} m/s")
print(f"tangential Acceleration: {at_B[-1]:.4f} m/s^2")
print(f"Normal Acceleration: {an_B[-1]:.4f} m/s^2")
print(f"Total Acceleration: {a_B[-1]:4f} m/s^2")

# 6.1: LINEAR KINEMATICS GRAPHS

# Trajectories of Points G and B
plt.figure(figsize=(8, 6))
plt.plot(z_G, y_G, color="green", label="Point G")
plt.plot(z_B, y_B, color="blue", label="Point B")
plt.scatter(0, 0, color="black", label="Pivot O")
plt.xlabel("Z Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Trajectories of Points G and B")
plt.axis("equal")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Linear Velocity vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, v_G, color="green", label="Point G")
plt.plot(t, v_B, color="blue", label="Point B")
plt.xlabel("Time (s)")
plt.ylabel("Linear Velocity Magnitude (m/s)")
plt.title("Linear Velocity vs Time")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Tangential Acceleration vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, at_G, color="green", label="Point G")
plt.plot(t, at_B, color="blue", label="Point B")
plt.xlabel("Time (s)")
plt.ylabel("Tangential Acceleration (m/s^2)")
plt.title("Tangential Acceleration vs Time")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Normal Acceleration vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, an_G, color="green", label="Point G")
plt.plot(t, an_B, color="blue", label="Point B")
plt.xlabel("Time (s)")
plt.ylabel("Normal Acceleration (m/s^2)")
plt.title("Normal Acceleration vs Time")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Total Acceleration vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, a_G, color="green", label="Point G")
plt.plot(t, a_B, color="blue", label="Point B")
plt.xlabel("Time (s)")
plt.ylabel("Total Acceleration (m/s^2)")
plt.title("Total Acceleration vs Time")
plt.legend()
plt.grid(True)
plt.tight_layout()

#7: Energy Analysis

# Kinetic Energy (J)
T = 0.5 * I_O * omega**2

# Gravitational Potential Energy (J)
V = K_g * (1 - np.cos(theta))

# Total Mechanical Energy (J)
E = T + V

# Motor Work (J)
W_m = tau_m * (theta - theta_0)

# Theoretical Mechanical Energy (J)
E_theoretical = E[0] + W_m

# Energy Balance Error (J)
energy_error = E - E_theoretical

# Maximum Absolute Energy Error
max_energy_error = np.max(np.abs(energy_error))

# Motor Power (W)
P_motor = tau_m * omega

# Display Results
print("\n7: ENERGY ANALYSIS")

print(f"Initial kinetic energy: {T[0]:.4f} J")
print(f"Final kinetic energy: {T[-1]:.4f} J")

print(f"Initial potential energy: {V[0]:.4f} J")
print(f"Final potential energy: {V[-1]:.4f} J")

print(f"Initial mechanical energy: {E[0]:.4f} J")
print(f"Final mechanical energy: {E[-1]:.4f} J")

print(f"Total motor work: {W_m[-1]:.4f} J")
print(f"Maximum energy error: {max_energy_error:.4e} J")

print(f"Peak motor power: {np.max(P_motor):.4f} W")
print(f"Average motor power: {W_m[-1]/t_impact:.4f} W")

#7.1: Energy Graphs

# Mechanical Energy vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, T, label="Kinetic Energy", color="blue")
plt.plot(t, V, label="Potential Energy", color="green")
plt.plot(t, E, label="Mechanical Energy", color="red",
         linestyle="--")
plt.xlabel("Time (s)")
plt.ylabel("Energy (J)")
plt.title("Mechanical Energy vs Time")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Motor Work and Mechanical Energy Gain
plt.figure(figsize=(8, 5))
plt.plot(t, W_m, color="blue", label="Motor Work")
plt.plot(t, E - E[0], color="red",
         linestyle="--", label="Mechanical Energy Gain")
plt.xlabel("Time (s)")
plt.ylabel("Energy (J)")
plt.title("Motor Work vs Mechanical Energy Gain")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Energy Balance Error
plt.figure(figsize=(8, 5))
plt.plot(t, energy_error, color="purple")
plt.xlabel("Time (s)")
plt.ylabel("Energy Error (J)")
plt.title("Numerical Energy Balance Error")
plt.grid(True)
plt.tight_layout()

# Motor Power vs Time
plt.figure(figsize=(8, 5))
plt.plot(t, P_motor / 1000, color="orange")
plt.xlabel("Time (s)")
plt.ylabel("Motor Power (kW)")
plt.title("Motor Power vs Time")
plt.grid(True)
plt.tight_layout()

#8: Golf Swing Animation

# Create Animation Figure
fig, ax = plt.subplots(figsize=(9, 8))

ax.set_xlim(-1.5, 0.4)
ax.set_ylim(-1.5, 0.3)
ax.set_aspect("equal")

ax.set_xlabel("Z Position (m)")
ax.set_ylabel("Y Position (m)")
ax.set_title("Golf Swing Robot Simulation")
ax.grid(True)

# Fixed Pivot O
ax.plot(0, 0, "ko", markersize=10, label="Pivot O")

# Complete Trajectories
ax.plot(z_G, y_G, "--", color="green", alpha=0.4)
ax.plot(z_B, y_B, "--", color="blue", alpha=0.4)

# Vertical Reference Line
ax.axvline(0, color="gray", linestyle=":", alpha=0.6)

# Moving Rigid Body
arm, = ax.plot([], [], color="black", linewidth=4)

# Moving Points G and B
point_G, = ax.plot([], [], "go", markersize=10,
                   label="Point G")

point_B, = ax.plot([], [], "bo", markersize=12,
                   label="Point B")

# Information Display
info_text = ax.text(
    0.03, 0.97, "",
    transform=ax.transAxes,
    verticalalignment="top",
    fontsize=11,
    bbox=dict(facecolor="white", alpha=0.9)
)

ax.legend(loc="lower left")
plt.tight_layout()

# Update Animation at Each Frame
def update(frame):

    # Update Rigid Body Position
    arm.set_data(
        [0, z_B[frame]],
        [0, y_B[frame]]
    )

    # Update Point G
    point_G.set_data(
        [z_G[frame]],
        [y_G[frame]]
    )

    # Update Point B
    point_B.set_data(
        [z_B[frame]],
        [y_B[frame]]
    )

    # Update Displayed Information
    info_text.set_text(
        f"Time: {t[frame]:.5f} s\n"
        f"Angle: {np.rad2deg(theta[frame]):.2f} deg\n"
        f"Angular velocity: {omega[frame]:.2f} rad/s\n"
        f"Clubhead speed: {v_B[frame]:.2f} m/s\n"
        f"Clubhead speed: {v_B[frame]/0.44704:.2f} mph"
    )

    return arm, point_G, point_B, info_text

# Select 100 Animation Frames
frames = np.linspace(0, len(t) - 1, 100, dtype=int)

# Create Animation
ani = FuncAnimation(
    fig,
    update,
    frames=frames,
    interval=40,
    blit=True,
    repeat=True,
    repeat_delay=1500
)

# Display All Graphs and Animation
ani.save("Golf_Swing_Animation.gif", writer="pillow", fps=25)
plt.show()

