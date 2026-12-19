from dataclasses import dataclass
@dataclass(frozen=True)
class RecoveryContext:
    goal_name: str; retries: int; max_retries: int; priority: int=1; remaining_tasks: int=0; recent_failures: int=0

def baseline_decide(c):
    return 'retry' if c.retries < c.max_retries else 'skip'

def decide(c, policy='baseline'):
    if policy=='baseline': return baseline_decide(c)
    raise ValueError(f'unknown recovery policy: {policy}')
