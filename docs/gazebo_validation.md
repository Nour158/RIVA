# RIVA | Pond trial, 26 December 2026

The navigator completed four legs in 58.3 simulated seconds. Three targets came within 30 cm of the simulated vessel origin. The third turn needs work.

| Target (m) | Advance (elapsed s) | Closest Gazebo distance (m) | Estimated distance at advance (m) |
|---|---:|---:|---:|
| 9, 0 | 23.0 | 0.030 | 0.262 |
| 12, 3 | 35.1 | 0.233 | 0.250 |
| 14, 3 | 44.7 | 0.655 | 1.094 |
| 16, 0 | 58.3 | 0.184 | 0.282 |

## Why did waypoint 3 count?

The supplied LOS guidance permits advancement after crossing the perpendicular line through a waypoint within max(3 × tolerance, 1.5 m) when pass-through is enabled. The estimated position (14.015, 4.094) fits this condition. The 2 m leg between targets 2 and 3 gave little room to turn. Repeat at a lower speed to test that hypothesis.

## Why did the vessel move after completion?

At completion the vessel was moving at 0.124 m/s. The last switch to neutral occurred at simulation time 528.46 s, 0.06 s after the completion status. Net displacement from neutral to recording end was 0.751 m. The vessel passed within 0.184 m of the last target and ended 0.311 m away. Neutral thrust permits coasting. Holding position would require a separate test.

## How accurate was localization?

The horizontal RMSE during active navigation was 0.309 m. Peak discrepancy was 0.586 m. Heading RMSE was 0.032 degrees. The online evaluator ended at 0.13 m and 0.1 degrees over 6,600 samples including stationary periods. The time windows and comparison methods differ.

## What did safety and stability checks show?

No E-stop, manual override, stale auto command or lost heartbeat flag appeared. Both ESC commands returned to 1500 microseconds. This trial did not exercise an emergency stop in motion. The 1 ms configuration completed one run. Different initial conditions and runtime prevent attributing the earlier crash to timestep alone.

## Method and reproduction

All 693,527 messages across 11 topics matched metadata counts. Compare 20 Hz Gazebo XY with linearly interpolated localization by simulation stamp from 470.1 through 528.4 s. Assume aligned map and odom axes and origins. Targets come from the supplied goal command. Closest distances use the entire recorded track. Status transitions have 0.1 s resolution.

Extract this package alongside the stability_20261226_131423 directory. Run python3 decode.py then python3 mission.py with NumPy, PyYAML and Matplotlib installed. The decoder targets this uncompressed MCAP layout. CSV thrust columns interpolate command estimates.

## Quick demonstration

Use only on the disconnected Ubuntu simulation machine with your built, patched Jazzy workspace. Stop previous sessions first. Run bash run.sh for the moving software stop or bash run.sh route for a fresh navigation trial. Both run without graphics, using a dedicated Gazebo partition and a local ROS domain. Each ends its own subprocesses. Save latest.txt before another run. Logs go under ~/RIVA_Experiments/quick_*. A timeout is inconclusive. Confirmation timing includes ROS delivery and status reporting. The check measures neutral output, not time to physical rest.

## Short presentation

Our catamaran estimates its position from simulated GNSS and IMU data. Line-of-sight guidance chooses a heading toward the route. The controller varies thrust between the two hulls to steer. A safety arbiter decides which commands reach the thrusters. Gazebo odometry provides an independent reference for evaluation. We demonstrated four advances in 58.3 seconds and found a wider turn at the third target. Our next improvement is to slow before short turns and evaluate actual closest approach alongside software completion.

The archived source passed 68 offline tests. The new runner still needs a ROS and Gazebo run. This bundle does not change the repository or resolve the earlier physics crash.
