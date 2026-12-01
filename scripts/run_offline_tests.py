#!/usr/bin/env python3
from pathlib import Path
import importlib.util,traceback
root=Path(__file__).resolve().parents[1]; tests=root/'tests/test_offline_logic.py'; spec=importlib.util.spec_from_file_location('t',tests); mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
failed=0
for name in sorted(n for n in dir(mod) if n.startswith('test_')):
    try: getattr(mod,name)(); print('PASS',name)
    except Exception: failed+=1; print('FAIL',name); traceback.print_exc()
raise SystemExit(1 if failed else 0)
