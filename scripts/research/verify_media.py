"""Verify screenshots against their capture manifest and check the associated runs."""
from pathlib import Path
import csv
import hashlib
import json
from PIL import Image

root = Path(__file__).resolve().parents[2] / 'media'
with (root / 'captures.csv').open(encoding='utf-8') as f:
    rows = list(csv.DictReader(f))
assert len({row['file'] for row in rows}) == len(rows)
images = list((root / 'screenshots').glob('*.png'))
images += list((root.parent / 'M7').glob('*/media/screenshots/*.png'))
assert {(root / row['file']).resolve() for row in rows} == {p.resolve() for p in images}
for row in rows:
    path = root / row['file']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['sha256'], path
    with Image.open(path) as im:
        assert im.size == (int(row['width']), int(row['height']))
        im.verify()

logs = root / 'logs'
for folder, count in [('v3', 4), ('keepout', 3)]:
    run_dir = root.parent / 'M7/patrol/media/logs' if folder == 'v3' else logs / folder
    summary = json.loads((run_dir / 'summary.json').read_text())
    assert summary['returned_home'] and summary['success_count'] == count
    with (run_dir / 'goal_records.csv').open(encoding='utf-8-sig') as f:
        attempts = list(csv.DictReader(f))
    assert attempts[-1]['name'] == 'HOME' and attempts[-1]['status'] == 'SUCCEEDED'
    if folder == 'keepout':
        assert [r['decision'] for r in attempts if r['name'] == 'P1'] == ['retry','retry','skip']
        nav = (run_dir / 'nav.log').read_text().splitlines()
        for ns in ('global', 'local'):
            assert any(ns + '_costmap.' in l and 'Received filter mask from /keepout_filter_mask' in l
                       and float(l.split('[INFO] [')[1].split(']')[0]) < summary['started_at']
                       for l in nav)
print(f"PASS: {len(rows)} original PNGs, two desktop patrols, both KeepoutFilter receipts before dispatch")
