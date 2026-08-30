#!/usr/bin/env python3
"""Export one FastF1 lap to the CSV schema used by the MATLAB project."""

from __future__ import annotations

import argparse
from pathlib import Path

import fastf1
import pandas as pd


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export Yas Marina car telemetry for MATLAB."
    )
    parser.add_argument("--year", type=int, default=2025)
    parser.add_argument("--event", default="Abu Dhabi")
    parser.add_argument("--session", default="Q")
    parser.add_argument(
        "--driver",
        default="",
        help="Optional three-letter driver code; default is session fastest lap.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("data/yas_marina_2025_Q_fastest.csv"),
    )
    parser.add_argument(
        "--cache",
        type=Path,
        default=Path("data/fastf1_cache"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    args.cache.mkdir(parents=True, exist_ok=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fastf1.Cache.enable_cache(str(args.cache))

    session = fastf1.get_session(args.year, args.event, args.session)
    session.load()
    laps = session.laps
    if args.driver:
        laps = laps.pick_drivers(args.driver.upper())
    lap = laps.pick_fastest()
    if lap is None:
        raise RuntimeError("FastF1 did not return a fastest lap for this selection.")

    car = lap.get_car_data().add_distance()
    exported = pd.DataFrame(
        {
            "Distance_m": car["Distance"].astype(float),
            "Time_s": car["Time"].dt.total_seconds(),
            "Speed_kph": car["Speed"].astype(float),
            "Throttle_pct": car["Throttle"].astype(float),
            "Brake": car["Brake"].astype(int),
            "RPM": car["RPM"].astype(float),
            "Gear": car["nGear"].astype(float),
            "DRS": car["DRS"].astype(float),
        }
    )
    exported = exported.dropna(subset=["Distance_m", "Speed_kph"])
    exported = exported.sort_values("Distance_m").drop_duplicates("Distance_m")
    exported["Year"] = args.year
    exported["Event"] = str(session.event["EventName"])
    exported["Session"] = args.session
    exported["Driver"] = str(lap["Driver"])
    exported["LapTime_s"] = float(lap["LapTime"].total_seconds())
    exported.to_csv(args.output, index=False)

    print(f"Exported {len(exported)} samples to {args.output}")
    print(
        f"{args.year} {session.event['EventName']} {args.session}: "
        f"{lap['Driver']}, {lap['LapTime'].total_seconds():.3f} s"
    )


if __name__ == "__main__":
    main()
