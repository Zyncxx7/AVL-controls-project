"""Diagnostic rotating equilibrium: trajectory and atmospheric sensitivity.

These chosen inputs illustrate a slow turning descent, not a validated spin.
Run from the project root after installing the stage 4 requirements.
"""
from math import atan2, cos, exp, isfinite, sin, sqrt
from pathlib import Path
import csv
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import solve as aircraft
from spin_trim import find_spin
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Explicit illustrative study choices, not measured aircraft spin data.
SPEED_KT = 83.50995366194356
HEADING_RATE_DEG_S = 2.0
THROTTLE = 0.0
ALTITUDE_M = 3000.0
BANK_DEG = 8.691368935930516
GUESS_DEG = [17.55,0.55,1.33,-25.47,0.003,0.13]
SECONDS = 180.0
DT = 0.001
OUTPUT = Path(__file__).resolve().parents[1]/"results"/"spin_example"


def simulate(angles, frozen_density, dt):
    alpha,beta,pitch,elevator,aileron,rudder = angles
    speed = SPEED_KT*aircraft.KNOT
    omega = HEADING_RATE_DEG_S*aircraft.DEG
    bank = BANK_DEG*aircraft.DEG
    state = [speed*cos(alpha)*cos(beta),speed*sin(beta),speed*sin(alpha)*cos(beta),
             -omega*sin(pitch),omega*sin(bank)*cos(pitch),omega*cos(bank)*cos(pitch),
             bank,pitch,0.,0.,0.,-ALTITUDE_M]
    stalled = 1
    history = []
    stop = "completed requested duration"
    sample_every = round(.1/dt)
    for step in range(round(SECONDS/dt)+1):
        alpha = atan2(state[2],state[0])
        stalled = aircraft.stall_state(alpha,stalled)
        # Stop rather than plot lift outside its supplied table as physical data.
        if not aircraft.ALPHA[0] <= alpha <= aircraft.ALPHA[-1]:
            stop = "left lift-table alpha range"; break
        if state[11] >= 0:
            stop = "reached ground altitude; no ground model"; break
        if step % sample_every == 0:
            V = sqrt(sum(v*v for v in state[:3]))/aircraft.KNOT
            heading_rate = (state[4]*sin(state[6])+state[5]*cos(state[6]))/cos(state[7])/aircraft.DEG
            history.append([step*dt,*state,V,alpha/aircraft.DEG,heading_rate,stalled])
        if step == round(SECONDS/dt): break
        down_for_density = -ALTITUDE_M if frozen_density else state[11]
        try:
            rates = aircraft.calculate_rates(*state[:9],down_for_density,THROTTLE,
                       elevator/aircraft.DEG,aileron/aircraft.DEG,rudder/aircraft.DEG,stalled)
        except ValueError as error:
            stop = str(error); break
        state = [value+dt*rate for value,rate in zip(state,rates)]
        if not all(isfinite(value) for value in state):
            raise RuntimeError("Nonfinite state; simulation is invalid.")
    return history,stop


if __name__ == "__main__":
    answer,rates,accepted = find_spin(SPEED_KT,HEADING_RATE_DEG_S,THROTTLE,ALTITUDE_M,BANK_DEG,GUESS_DEG)
    if not accepted: raise RuntimeError("No accepted numerical equilibrium for this example.")
    angles = [float(x) for x in answer.x]
    OUTPUT.mkdir(exist_ok=True)
    runs = []
    for frozen in (True,False):
        history,stop = simulate(angles,frozen,DT)
        label = "Frozen density" if frozen else "Varying density"
        with (OUTPUT/("frozen_density.csv" if frozen else "varying_density.csv")).open("w",newline="") as file:
            table = csv.writer(file)
            table.writerow(["time_s","u","v","w","p","q","r","bank_rad","pitch_rad","heading_rad","north_m","east_m","down_m","speed_kt","alpha_deg","heading_rate_deg_s","stalled"])
            table.writerows(history)
        runs.append((label,history,stop))
    fine, fine_stop = simulate(angles,False,DT/2)
    n = min(len(fine),len(runs[1][1]))
    position_difference = max(sqrt(sum((fine[i][j]-runs[1][1][i][j])**2 for j in (10,11,12))) for i in range(n))

    fig = plt.figure(figsize=(9,7));ax=fig.add_subplot(111,projection="3d")
    for label,h,stop in runs:
        ax.plot([r[10] for r in h],[r[11] for r in h],[-r[12] for r in h],label=label)
        ax.scatter(h[-1][10],h[-1][11],-h[-1][12],s=25)
    ax.scatter(0,0,ALTITUDE_M,color="black",s=30,label="Initial state")
    ax.set(xlabel="North (m)",ylabel="East (m)",zlabel="Altitude (m)",
           title="Numerical slow-turn example | 2 deg/s initial heading rate\nNot a validated developed spin")
    north = [r[10] for _,h,_ in runs for r in h]
    east = [r[11] for _,h,_ in runs for r in h]
    height = [-r[12] for _,h,_ in runs for r in h]
    ax.set_box_aspect((max(north)-min(north),max(east)-min(east),max(height)-min(height)))
    ax.legend();fig.tight_layout();fig.savefig(OUTPUT/"trajectory.png",dpi=180);plt.close(fig)
    fig,axes=plt.subplots(4,1,figsize=(9,10),sharex=True)
    for label,h,stop in runs:
        time=[r[0] for r in h]
        for ax,index in zip(axes,[13,14,15,12]):
            ax.plot(time,[(-r[index] if index==12 else r[index]) for r in h],label=label)
    for ax,label in zip(axes,["Airspeed (kt)","Alpha (deg)","Heading rate (deg/s)","Altitude (m)"]):
        ax.set_ylabel(label);ax.grid(alpha=.3)
    axes[0].legend();axes[-1].set_xlabel("Time (s)")
    fig.suptitle("Constant controls from a local equilibrium | no validated spin claim")
    fig.tight_layout();fig.savefig(OUTPUT/"time_history.png",dpi=180);plt.close(fig)
    summary={"inputs":{"speed_kt":SPEED_KT,"heading_rate_deg_s":HEADING_RATE_DEG_S,"throttle":THROTTLE,"altitude_m":ALTITUDE_M,"bank_deg":BANK_DEG},
             "angles_deg":dict(zip(["alpha","beta","pitch","elevator","aileron","rudder"],[x/aircraft.DEG for x in angles])),
             "initial_accel_m_s2":list(rates[:3]),"initial_angular_accel_rad_s2":list(rates[3:6]),
             "initial_descent_m_s":rates[11],"nominal_revolution_s":360/HEADING_RATE_DEG_S,
             "numerical_equilibrium":bool(accepted),"validated_spin":False,
             "varying_density_step_halving_max_position_difference_m":position_difference,
             "runs":[{"label":label,"last_saved_time_s":h[-1][0],"stop":stop,"final_speed_kt":h[-1][13],"alpha_range_deg":[min(r[14] for r in h),max(r[14] for r in h)],"final_heading_rate_deg_s":h[-1][15],"final_altitude_m":-h[-1][12]} for label,h,stop in runs]}
    V = SPEED_KT*aircraft.KNOT
    alpha,beta,pitch,elevator,aileron,rudder = angles
    cd = aircraft.CD_ZERO + aircraft.interpolate(alpha,aircraft.CD_ALPHA,aircraft.CD_WING)
    cd += aircraft.CD_DE*abs(elevator) + aircraft.CD_BETA*abs(beta)
    drag = .5*1.225*exp(-ALTITUDE_M/8500)*V*V*aircraft.S*cd
    gravity_power = aircraft.MASS*aircraft.G*rates[11]
    summary["nominal_horizontal_radius_m"] = sqrt(V*V-rates[11]**2)/(HEADING_RATE_DEG_S*aircraft.DEG)
    summary["initial_energy_check"] = {"gravity_power_W":gravity_power,"drag_dissipation_W":drag*V,
                                       "relative_difference":abs(gravity_power-drag*V)/gravity_power}
    summary["assessment"] = "Numerically consistent slow stalled-branch turning descent, not a validated developed C172 spin. Lateral rate derivatives hold their alpha endpoints; post-stall rotary behaviour and loading are unvalidated."
    (OUTPUT/"summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
    print(json.dumps(summary,indent=2))
