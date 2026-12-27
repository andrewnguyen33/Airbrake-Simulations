import csv
import math
from pathlib import Path

import numpy as np
from rocketpy import EmptyMotor, Environment, Flight, Rocket


# Initial flight state 
ALTITUDE_AGL_M = 685.8
VERTICAL_VELOCITY_MPS = 256.41
TILT_DEG = 10.0
PRESSURE_PA = 86515.38  # At the initial flight altitude, not at the launch pad.
TEMPERATURE_K = 279.6  # At the initial flight altitude.

# Vehicle
MASS_KG = 25.62  # Total post-burn vehicle mass
RADIUS_M = 0.0789  # 6.2 in body diameter.
INERTIA_KG_M2 = (22.5, 22.5, 0.09)  #made up inertia values

# Drag: total-vehicle CdA in m^2 by deployment fraction and Mach number.
CDA_TABLE = Path(__file__).resolve().parents[1] / "data" / "light_fury_cda.csv"
DEPLOYMENT = 0.0  # Fixed airbrake deployment, 0.0 to 1.0.

# Environment
ELEVATION_M = 0.0  
GRAVITY_MPS2 = 9.80665
GAS_CONSTANT = 287.05287
LAPSE_RATE = 0.0065
MAX_TIME_S = 120.0
MAX_TIME_STEP_S = 0.01


def initial_solution():
    """Return [t, x, y, z, vx, vy, vz, e0, e1, e2, e3, w1, w2, w3].

    RocketPy uses east/north/up coordinates and altitude above sea level.
    Tilt and horizontal motion point east; no initial body rates.
    """
    tilt = math.radians(TILT_DEG)
    return [
        0.0,
        0.0, 0.0, ELEVATION_M + ALTITUDE_AGL_M,
        VERTICAL_VELOCITY_MPS * math.tan(tilt), 0.0, VERTICAL_VELOCITY_MPS,
        math.cos(tilt / 2), 0.0, math.sin(tilt / 2), 0.0,
        0.0, 0.0, 0.0,
    ]
# initial solution that hold x-y-z coordinates, x-y-z velocities, and euler angles.

def make_environment():
    """Linear-lapse-rate atmosphere through the initial state, zero wind."""
    env = Environment(gravity=GRAVITY_MPS2, elevation=ELEVATION_M)
    reference_z = ELEVATION_M + ALTITUDE_AGL_M
    exponent = GRAVITY_MPS2 / (GAS_CONSTANT * LAPSE_RATE)

    def temperature(z):
        return max(TEMPERATURE_K - LAPSE_RATE * (z - reference_z), 1.0)

    def pressure(z):
        return PRESSURE_PA * (temperature(z) / TEMPERATURE_K) ** exponent

    env.set_atmospheric_model(
        type="custom_atmosphere",
        pressure=pressure,
        temperature=temperature,
        wind_u=0.0,
        wind_v=0.0,
    )
    return env

# creates the initial environment within simulator based on set pressure and temperature values

def load_cda():
    """Return cda(deployment, mach), interpolated and clamped to the table limits."""
    curves = {}
    with CDA_TABLE.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            curve = curves.setdefault(float(row["deployment_fraction"]), [])
            curve.append((float(row["mach"]), float(row["cda_m2"])))
    deployments = sorted(curves)
    curves = {u: np.array(sorted(curves[u])).T for u in deployments}

    def cda(deployment, mach):
        at_mach = [np.interp(mach, *curves[u]) for u in deployments]
        return float(np.interp(deployment, deployments, at_mach))

    return cda

#load light_fury_cda table

def make_rocket():
    cda = load_cda() 
    reference_area = math.pi * RADIUS_M**2

    def drag_coefficient(mach):
        return cda(DEPLOYMENT, mach) / reference_area

    rocket = Rocket(
        radius=RADIUS_M,
        mass=MASS_KG,
        inertia=INERTIA_KG_M2,
        power_off_drag=drag_coefficient,
        power_on_drag=drag_coefficient,  # Unused: no burning motor.
        center_of_mass_without_motor=0.0,
        coordinate_system_orientation="tail_to_nose",
    )
    # Spent motor hardware is already included in MASS_KG and INERTIA_KG_M2.
    rocket.add_motor(EmptyMotor(), position=0.0)
    return rocket


def controller_function(
    time, sampling_rate, state, state_history, observed_variables, air_brakes, sensors, environment
):
    # Work in progress: not yet attached to the rocket.
    altitude_ASL = state[2]
    altitude_AGL = altitude_ASL - environment.elevation
    vx, vy, vz = state[3], state[4], state[5]

    # Get winds in x and y directions
    wind_x, wind_y = environment.wind_velocity_x(altitude_ASL), environment.wind_velocity_y(altitude_ASL)

#create flight environment and flight simulation
def main():
    env = make_environment()
    flight = Flight(
        rocket=make_rocket(),
        environment=env,
        rail_length=1.0,  # Ignored when an airborne initial_solution is given.
        initial_solution=initial_solution(),
        terminate_on_apogee=True,
        max_time=MAX_TIME_S,
        max_time_step=MAX_TIME_STEP_S,  # Adaptive solver limit, not a fixed step.
        simulation_mode="6 DOF",
        name="Drag-only coast",
    )

    flight.plots.trajectory_3d()
    if flight.apogee_time == 0:
        raise RuntimeError("Apogee was not detected before the simulation ended")
    print(f"Apogee AGL: {flight.apogee - env.elevation:.3f} m")
    print(f"Time from coast start to apogee: {flight.apogee_time:.3f} s")


if __name__ == "__main__":
    main()
