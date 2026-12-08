"""RocketPy coast-phase simulation from this repository's flight state.

All inputs are fixed constants below. This is a drag-only model with a
constant drag coefficient, not a complete aerodynamic/stability model.
"""

import math

from rocketpy import EmptyMotor, Environment, Flight, Rocket


# Initial flight state (matches src/main.cpp).
ALTITUDE_AGL_M = 996.515
VERTICAL_VELOCITY_MPS = 200.27
TILT_DEG = 10.0
PRESSURE_PA = 83047.0  # At the initial flight altitude, not at the launch pad.
TEMPERATURE_K = 317.30  # At the initial flight altitude.

# Vehicle. PLACEHOLDERS: replace with measured values.
MASS_KG = 30.39  # Total post-burn vehicle mass, including spent motor hardware.
RADIUS_M = 0.078  # PLACEHOLDER body radius.
INERTIA_KG_M2 = (22.5, 22.5, 0.09)  # PLACEHOLDER I11, I22, I33 about the CG.
DRAG_COEFFICIENT = 0.5  # PLACEHOLDER constant Cd, referenced to pi * RADIUS_M**2.

# Environment and solver (matches include/airbrake/simulation_config.hpp).
ELEVATION_M = 0.0  # Computational datum, not a known launch site.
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


def make_rocket():
    """Coast-only rocket: no thrust, constant drag, CG at the body origin."""
    rocket = Rocket(
        radius=RADIUS_M,
        mass=MASS_KG,
        inertia=INERTIA_KG_M2,
        power_off_drag=DRAG_COEFFICIENT,
        power_on_drag=DRAG_COEFFICIENT,  # Unused: no burning motor.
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
    if flight.apogee_time == 0:
        raise RuntimeError("Apogee was not detected before the simulation ended")
    print(f"Apogee AGL: {flight.apogee - env.elevation:.3f} m")
    print(f"Time from coast start to apogee: {flight.apogee_time:.3f} s")


if __name__ == "__main__":
    main()
