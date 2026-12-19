from pathlib import Path
import argparse
import subprocess
import time

def run(args):
    completed=subprocess.run(args,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,check=False)
    if completed.returncode != 0:
        raise RuntimeError(f"command failed ({completed.returncode}): {' '.join(args)}\n{completed.stdout}")
    if not completed.stdout.strip():
        raise RuntimeError(f"command returned no data: {' '.join(args)}")
    return completed.stdout

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--out',default='results/M0'); ns=ap.parse_args(); p=Path(ns.out); p.mkdir(parents=True,exist_ok=True)
    for name,cmd in [('nodes',['ros2','node','list']),('topics',['ros2','topic','list','-t']),('actions',['ros2','action','list','-t'])]:
        (p/f'{name}.txt').write_text(run(cmd),encoding='utf-8')
    (p/'captured_at.txt').write_text(time.strftime('%Y-%m-%d %H:%M:%S'),encoding='utf-8')
if __name__=='__main__': main()
