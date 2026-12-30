# Short academic discussion (for the thesis "Discussion" chapter)

**What was done.** Team A designed and implemented the localization, guidance and control software of an autonomous
waste-collecting catamaran as ROS 2 packages, with every algorithm separated from the middleware so it could be tested in
isolation. A 3-DOF manoeuvring model built from the vessel's CAD mass properties was used to test the complete loop
(sensors → estimator → guidance → controller → safety arbiter → thrusters) in 14 scenarios.

**What the results show.** With ideal sensors the vessel passed five waypoints within 0.26 m and held heading within
0.2° after each step, so the guidance and control laws are sound for this hull model. With a realistic low-cost GNSS
(CEP50 2.5 m) the same mission was only reliable with a 2 m acceptance radius. The limiting factor is therefore the
position sensor, not the control law: a 0.5 m requirement implies RTK-GNSS or a local reference such as visual
servoing on the target, which is why the final approach to waste items is handed to vision.

**Design choices worth defending.** (1) Integral LOS instead of plain LOS, because a steady current produced a
persistent ~1 m cross-track offset that crossed the safety margin. (2) No closed-loop speed control, because no sensor on
the boat measures speed through water at the required accuracy; an honest open-loop feed-forward was preferred to a loop
closed on noise. (3) One safety arbiter as the only writer to the actuators, with an independent MCU watchdog, so that a
software fault upstream can only make the boat stop. (4) Simulator ground truth was isolated from the estimator, so the
reported localization errors are real estimator errors in simulation.

**Validity and threats.** All results come from a simulator whose hydrodynamic and thruster parameters are estimates;
the controller was even given a deliberately different thrust map from the simulated one, which produced a ≈10 % speed
shortfall. External validity therefore depends on the planned bollard, speed and heading trials. ROS 2 and Gazebo
integration were written but not executed in this phase.

**Contribution.** A tested, open, small-scale reference implementation for low-cost autonomous surface vessels in
constrained waterways (Nile canals), with explicit health states, a geofence that accounts for current, and a
documented interface contract between team members.
