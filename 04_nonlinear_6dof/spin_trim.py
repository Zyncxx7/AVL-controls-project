"""Local steady-spin equilibrium using the existing 6DOF equations."""
from math import acos, cos, isfinite, sin
from scipy.optimize import least_squares
import solve as aircraft

# STUDY INPUTS. Supply these explicitly; no spin condition is assumed.
SPEED_KT = None
HEADING_RATE_DEG_S = None
THROTTLE = None
ALTITUDE_M = None
BANK_DEG = None

# NUMERICAL SETTINGS. These are starting guesses, not prescribed flight states.
# Order: alpha, beta, pitch, elevator, aileron, rudder; all in degrees here.
INITIAL_GUESS_DEG = [18., 0., -30., -5., 0., 0.]
ACCEL_TOL = 1e-6       # m/s2
ANGULAR_TOL = 1e-7     # rad/s2


def spin_rates(unknowns, speed, heading_rate, throttle, altitude, bank):
    """Return the 12 rates at a trial spin state. All angles here are radians."""
    alpha, beta, pitch, elevator, aileron, rudder = unknowns

    # Air-relative velocity components in body axes.
    u = speed*cos(alpha)*cos(beta)
    v = speed*sin(beta)
    w = speed*sin(alpha)*cos(beta)

    # Project the heading rate onto body axes for constant bank and pitch.
    p = -heading_rate*sin(pitch)
    q = heading_rate*sin(bank)*cos(pitch)
    r = heading_rate*cos(bank)*cos(pitch)

    heading = 0.0
    down = -altitude
    stalled = 1
    elevator_deg = elevator/aircraft.DEG
    aileron_deg = aileron/aircraft.DEG
    rudder_deg = rudder/aircraft.DEG

    return aircraft.calculate_rates(
        u, v, w, p, q, r, bank, pitch, heading, down,
        throttle, elevator_deg, aileron_deg, rudder_deg, stalled)


def residuals(unknowns, speed, heading_rate, throttle, altitude, bank):
    # The six equations to solve are u_dot = v_dot = w_dot = p_dot = q_dot = r_dot = 0.
    rates = spin_rates(unknowns, speed, heading_rate, throttle, altitude, bank)
    u_dot, v_dot, w_dot, p_dot, q_dot, r_dot = rates[:6]
    return [u_dot, v_dot, w_dot, p_dot, q_dot, r_dot]


def find_spin(speed_kt, heading_rate_deg_s, throttle, altitude_m, bank_deg,
              guess_deg=INITIAL_GUESS_DEG):
    """Solve alpha, beta, pitch and all three control deflections at a given bank."""
    if not all(isfinite(v) for v in (speed_kt,heading_rate_deg_s,throttle,altitude_m,bank_deg)):
        raise ValueError("Study inputs must be finite.")
    if speed_kt*aircraft.KNOT < 1 or heading_rate_deg_s == 0:
        raise ValueError("Require positive forward airspeed >= 1 m/s and nonzero heading rate.")
    if not 0 <= throttle <= 1 or altitude_m < 0 or abs(bank_deg) >= 180:
        raise ValueError("Require throttle 0..1, altitude >= 0 and bank strictly between -180 and 180 deg.")
    speed = speed_kt*aircraft.KNOT
    heading_rate = heading_rate_deg_s*aircraft.DEG
    bank = bank_deg*aircraft.DEG
    guess = [value*aircraft.DEG for value in guess_deg]

    # Source alpha/beta domains and XML control travels. Aileron uses LEFT sign.
    pitch_limit = acos(0.1) - 1e-6  # stay inside the existing Euler-angle guard
    # Order: alpha, beta, pitch, elevator, aileron, rudder (all radians).
    lower = [0.09, -0.349, -pitch_limit,
             -28*aircraft.DEG, -20*aircraft.DEG, -16*aircraft.DEG]
    upper = [0.36, 0.349, pitch_limit,
              23*aircraft.DEG,  15*aircraft.DEG,  16*aircraft.DEG]
    args = (speed, heading_rate, throttle, altitude_m, bank)
    answer = least_squares(residuals, guess, args=args, bounds=(lower,upper),
                           method="trf", x_scale="jac", max_nfev=1000,
                           ftol=1e-11, xtol=1e-11, gtol=1e-11)
    rates = spin_rates(answer.x, speed, heading_rate, throttle, altitude_m, bank)
    alpha, beta, pitch, elevator, aileron, rudder = answer.x
    u_dot, v_dot, w_dot, p_dot, q_dot, r_dot = rates[:6]
    bank_dot, pitch_dot, heading_dot = rates[6:9]
    down_dot = rates[11]

    # Each check corresponds to one part of the steady-spin definition.
    velocity_constant = max(abs(u_dot), abs(v_dot), abs(w_dot)) <= ACCEL_TOL
    body_rates_constant = max(abs(p_dot), abs(q_dot), abs(r_dot)) <= ANGULAR_TOL
    attitude_constant = max(abs(bank_dot), abs(pitch_dot)) <= 1e-10
    heading_rate_correct = abs(heading_dot-heading_rate) <= 1e-10
    descending = down_dot > 0
    still_stalled = aircraft.stall_state(alpha, 1) == 1

    accepted = (velocity_constant and body_rates_constant and attitude_constant
                and heading_rate_correct and descending and still_stalled)
    return answer, rates, accepted


if __name__ == "__main__":
    if None in (SPEED_KT,HEADING_RATE_DEG_S,THROTTLE,ALTITUDE_M,BANK_DEG):
        raise ValueError("Set the five STUDY INPUTS at the top before running.")
    answer, rates, accepted = find_spin(
        SPEED_KT,HEADING_RATE_DEG_S,THROTTLE,ALTITUDE_M,BANK_DEG)

    alpha, beta, pitch, elevator, aileron, rudder = answer.x
    u_dot, v_dot, w_dot, p_dot, q_dot, r_dot = rates[:6]

    print("Equilibrium candidate:", accepted)
    print("Solver message:", answer.message)
    print("u_dot, v_dot, w_dot (m/s2):", u_dot, v_dot, w_dot)
    print("p_dot, q_dot, r_dot (rad/s2):", p_dot, q_dot, r_dot)
    print("Trial values; only an equilibrium if accepted above:")
    print("Alpha (deg):", alpha/aircraft.DEG)
    print("Beta (deg):", beta/aircraft.DEG)
    print("Pitch (deg):", pitch/aircraft.DEG)
    print("Elevator (deg):", elevator/aircraft.DEG)
    print("Aileron (deg):", aileron/aircraft.DEG)
    print("Rudder (deg):", rudder/aircraft.DEG)
    print("Descent rate (m/s):", rates[11])

    if alpha > 0.094:
        print("Data limit: lateral rate derivatives use held endpoint values.")
    if alpha > aircraft.CD_ALPHA[-1]:
        print("Data limit: wing drag uses its held endpoint value.")
    advance_ratio = SPEED_KT*aircraft.KNOT/(aircraft.PROP_RPM/60*aircraft.PROP_DIAMETER)
    if not aircraft.PROP_J[0] <= advance_ratio <= aircraft.PROP_J[-1]:
        print("Data limit: propeller advance ratio is outside the source range.")
    print("This is a mathematical model candidate, not a validated aircraft spin.")
