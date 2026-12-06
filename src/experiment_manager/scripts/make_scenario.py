#!/usr/bin/env python3
"""Generate a PAIRSim scenario file.

Scenarios in ``~/PAIRSIM_config/Scenarios`` are plain JSON, so a run can be set
up without touching the GUI. This is the seed of the automated experiment
pipeline: the full matrix needs scenarios generated, not clicked.

The ``SelectedTrack`` integer mapping is not documented and could not be
recovered from the binary, so it is a parameter here. Identify it empirically
with ``identify_track.py`` -- each track sits at a different real-world
location, so one GPS fix names it unambiguously.

    python3 make_scenario.py lap2lap_lvms --track 2 --pit --hot-start
"""

import argparse
import json
import os

SCENARIO_DIR = os.path.expanduser("~/PAIRSIM_config/Scenarios")

# ControlType / SpawnPositionIdx values are copied from the shipped Default.dat
# rather than guessed. Verify against the GUI once before trusting a long run.
CONTROL_TYPE_ROS = 0


def build(name, track, num_cars, pit, hot_start, mode_switch, control_type=CONTROL_TYPE_ROS):
    cars = []
    for i in range(3):  # Default.dat always carries three car slots
        cars.append(
            {
                "CarNum": 1 if i == 0 else 0,
                "ControlType": control_type,
                "SpawnPositionIdx": i,
                "CameraPriority": 10,
                "CameraMode": 0,
                "Color": 9 if i == 0 else 0,
                "RosDomain": i,
            }
        )
    return {
        "Name": name,
        "Version": 1,
        "NumCars": num_cars,
        "SelectedTrack": track,
        "HotStart": hot_start,
        "IsPit": pit,
        "ModeSwitchState": mode_switch,
        "lat_input": 0.0,
        "lon_input": 0.0,
        "height_input": 0.0,
        "yaw_input": 0.0,
        "Cars": cars,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("name", help="scenario name; also the .dat filename")
    p.add_argument("--track", type=int, required=True, help="SelectedTrack index")
    p.add_argument("--cars", type=int, default=1)
    p.add_argument("--control-type", type=int, default=CONTROL_TYPE_ROS,
                   help="Car ControlType. Undocumented; identify empirically -- "
                        "only the ROS value starts the vehicle ROS interface "
                        "that publishes /vehicle_data and consumes /vehicle_inputs.")
    p.add_argument(
        "--pit",
        action="store_true",
        help="Pitlane spawn. The normal LVMS spawn is ~90 m from the reference "
        "path and behind a retaining wall, so a path-only follower cannot start "
        "from it.",
    )
    p.add_argument(
        "--hot-start",
        action="store_true",
        help="Skip the orange-flag crank sequence; Raptor comes up in DRIVING.",
    )
    p.add_argument(
        "--mode-switch",
        action="store_true",
        help="External race control. Required for headless/batch runs.",
    )
    args = p.parse_args()

    os.makedirs(SCENARIO_DIR, exist_ok=True)
    path = os.path.join(SCENARIO_DIR, f"{args.name}.dat")
    scenario = build(
        args.name, args.track, args.cars, args.pit, args.hot_start, args.mode_switch,
        args.control_type
    )
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(scenario, handle, indent=2)

    print(f"wrote {path}")
    print(
        f"  track={args.track} cars={args.cars} pit={args.pit} "
        f"hot_start={args.hot_start} mode_switch={args.mode_switch}"
    )
    print("  PAIRSim reads scenarios at startup - restart the simulator to see it.")


if __name__ == "__main__":
    main()
