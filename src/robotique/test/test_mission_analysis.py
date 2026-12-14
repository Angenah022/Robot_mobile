"""Tests for reading saved mission CSV files."""

import csv

from robot_livreur.mission_analysis import (
    read_event_counts,
    read_mission_summary,
)


def test_analysis_reads_summary_and_counts_safety_events(tmp_path):
    with (tmp_path / 'mission_summary.csv').open(
        'w', newline='', encoding='utf-8'
    ) as output:
        writer = csv.DictWriter(
            output,
            fieldnames=['algorithm', 'status'],
        )
        writer.writeheader()
        writer.writerow({'algorithm': 'Dijkstra', 'status': 'completed'})

    with (tmp_path / 'events.csv').open(
        'w', newline='', encoding='utf-8'
    ) as output:
        writer = csv.DictWriter(output, fieldnames=['event'])
        writer.writeheader()
        writer.writerow({'event': 'safety_stop'})
        writer.writerow({'event': 'safety_resume'})
        writer.writerow({'event': 'safety_stop'})

    assert read_mission_summary(tmp_path) == [
        {'algorithm': 'Dijkstra', 'status': 'completed'}
    ]
    assert read_event_counts(tmp_path) == {
        'safety_stop': 2,
        'safety_resume': 1,
    }
