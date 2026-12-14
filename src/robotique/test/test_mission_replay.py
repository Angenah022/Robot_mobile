"""Tests for offline mission replay and localization analysis."""

import csv

from robot_livreur.mission_replay import (
    read_event_rows,
    read_status_rows,
    summarize_mission,
)


def test_replay_analysis_reads_saved_localization_loss(tmp_path):
    with (tmp_path / 'mission_status.csv').open(
        'w', newline='', encoding='utf-8'
    ) as output:
        writer = csv.DictWriter(
            output,
            fieldnames=[
                'mission_elapsed_s',
                'pose_x_m',
                'pose_y_m',
                'localization_state',
            ],
        )
        writer.writeheader()
        writer.writerow({
            'mission_elapsed_s': '2.0',
            'pose_x_m': '1.25',
            'pose_y_m': '-2.5',
            'localization_state': 'STALE',
        })
        writer.writerow({
            'mission_elapsed_s': '4.0',
            'pose_x_m': '1.75',
            'pose_y_m': '-2.0',
            'localization_state': 'OK',
        })

    with (tmp_path / 'mission_events.csv').open(
        'w', newline='', encoding='utf-8'
    ) as output:
        writer = csv.DictWriter(
            output,
            fieldnames=['wall_time', 'source', 'event', 'reason', 'details'],
        )
        writer.writeheader()
        writer.writerow({
            'wall_time': '123',
            'source': 'safety_monitor',
            'event': 'safety_stop',
            'reason': 'localization_tf_timeout',
            'details': 'TF localization lost.',
        })

    status_rows = read_status_rows(tmp_path)
    event_rows = read_event_rows(tmp_path)
    summary = summarize_mission(tmp_path)

    assert len(status_rows) == 2
    assert len(event_rows) == 1
    assert summary['duration_s'] == 4.0
    assert summary['localization_loss_count'] == 1
    assert summary['first_localization_loss']['pose_x_m'] == '1.25'