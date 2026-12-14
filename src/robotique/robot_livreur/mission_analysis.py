"""Read mission summaries and safety events from recorded delivery runs."""

import argparse
from collections import Counter
import csv
from pathlib import Path


def read_mission_summary(recording_directory: Path) -> list[dict[str, str]]:
    """Load mission summary rows from one recording directory."""
    summary_path = recording_directory / 'mission_summary.csv'
    if not summary_path.is_file():
        raise FileNotFoundError(
            f'Mission summary not found: {summary_path}'
        )
    with summary_path.open(newline='', encoding='utf-8') as source:
        return list(csv.DictReader(source))


def read_event_counts(recording_directory: Path) -> Counter[str]:
    """Count recorded event types from one mission."""
    events_path = recording_directory / 'events.csv'
    if not events_path.is_file():
        return Counter()
    with events_path.open(newline='', encoding='utf-8') as source:
        return Counter(
            row['event']
            for row in csv.DictReader(source)
            if row.get('event')
        )


def analyze_missions(recording_directories: list[Path]) -> None:
    """Print mission metrics and event counts for comparison."""
    for recording_directory in recording_directories:
        summaries = read_mission_summary(recording_directory)
        if not summaries:
            print(f'{recording_directory}: aucune mission terminée enregistrée.')
            continue

        print(f'\nMission : {recording_directory}')
        print(
            'Algorithme | État | Temps (s) | Plan (m) | '
            'Parcouru (m) | Min. LiDAR (m) | Pose odométrique'
        )
        for row in summaries:
            pose = (
                f"({row['pose_x_m']}, {row['pose_y_m']}) "
                f"{row['pose_frame']}"
            )
            print(
                f"{row['algorithm']} | {row['status']} | "
                f"{float(row['duration_s']):.2f} | "
                f"{float(row['planned_path_m']):.2f} | "
                f"{float(row['distance_travelled_m']):.2f} | "
                f"{row['minimum_lidar_range_m'] or 'N/D'} | {pose}"
            )

        event_counts = read_event_counts(recording_directory)
        if event_counts:
            print(
                'Événements : '
                + ', '.join(
                    f'{event}={count}'
                    for event, count in sorted(event_counts.items())
                )
            )


def main(args: list[str] | None = None) -> None:
    """Run offline analysis for one or more mission recording folders."""
    parser = argparse.ArgumentParser(
        description='Compare CSV summaries and safety events from missions.'
    )
    parser.add_argument(
        'recording_directories',
        nargs='+',
        type=Path,
        help='One or more folders under ~/robot_livreur_ws/recordings.',
    )
    options = parser.parse_args(args)
    analyze_missions(options.recording_directories)
