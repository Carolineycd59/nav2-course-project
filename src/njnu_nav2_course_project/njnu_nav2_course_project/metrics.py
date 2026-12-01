from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import csv
import json
import time


@dataclass
class GoalRecord:
    name: str
    status: str
    start_wall: float
    end_wall: float
    retries: int
    planned_length_m: float | None = None
    nav_time_sec: float | None = None
    task: str = ''
    task_result: str = ''
    attempt: int = 1
    decision: str = ''


class MetricsLogger:
    def __init__(self, profile_code='unknown', assigned_goal_names=()):
        self.profile_code = profile_code
        self.assigned_goal_names = tuple(assigned_goal_names)
        self.started_at = time.time()
        self.records = []
        self.recovery_events = []
        self.replans = 0
        self.recoveries = 0
        self.skipped = 0
        self.aborted = False
        self.returned_home = False
        self.home_status = 'NOT_ATTEMPTED'

    def add(self, record):
        self.records.append(record)

    def add_recovery_event(self, event):
        self.recovery_events.append(dict(event))

    def summary(self):
        assigned = tuple(self.assigned_goal_names)
        successful_names = {
            record.name for record in self.records
            if record.name in assigned and record.status == 'SUCCEEDED'
        }
        durations = [record.nav_time_sec for record in self.records if record.nav_time_sec is not None]
        lengths = [record.planned_length_m for record in self.records if record.planned_length_m is not None]
        elapsed = max(0.0, time.time() - self.started_at)
        if self.aborted:
            mission_status = 'ABORTED_RETURNED_HOME' if self.returned_home else 'ABORTED_HOME_FAILED'
        elif len(successful_names) == len(assigned):
            mission_status = 'SUCCEEDED' if self.returned_home else 'GOALS_COMPLETE_HOME_FAILED'
        else:
            mission_status = 'COMPLETED_WITH_SKIPS' if self.returned_home else 'INCOMPLETE_HOME_FAILED'
        goal_count = len(assigned)
        success_count = len(successful_names)
        return {
            'profile_code': self.profile_code,
            'started_at': self.started_at,
            'finished_at': time.time(),
            'goal_count': goal_count,
            'assigned_goal_count': goal_count,
            'attempt_count': sum(record.name != 'HOME' for record in self.records),
            'success_count': success_count,
            'success_rate': success_count / goal_count if goal_count else 1.0,
            'navigation_time_sec': round(sum(durations), 6),
            'task_time_sec': round(elapsed, 6),
            'planned_route_length_m': round(sum(lengths), 6),
            'replans': self.replans,
            'recoveries': self.recoveries,
            'recovery_events': len(self.recovery_events),
            'skipped': self.skipped,
            'aborted': self.aborted,
            'returned_home': self.returned_home,
            'home_status': self.home_status,
            'mission_status': mission_status,
        }

    def save(self, out, summary_override=None):
        path = Path(out)
        path.mkdir(parents=True, exist_ok=True)
        fields = list(GoalRecord.__dataclass_fields__)
        with (path / 'goal_records.csv').open('w', newline='', encoding='utf-8-sig') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(asdict(record) for record in self.records)
        with (path / 'recovery_events.jsonl').open('w', encoding='utf-8') as stream:
            for event in self.recovery_events:
                stream.write(json.dumps(event, ensure_ascii=False) + '\n')
        summary = self.summary() if summary_override is None else summary_override
        (path / 'summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8'
        )
