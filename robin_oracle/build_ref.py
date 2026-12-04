"""Regenerate ref/ from poses/ with Blender + mmd_tools (see README.md).

    python -I build_ref.py [--out DIR] [--work DIR] [--poses DIR] [pose names...]

One fresh Blender process per pose (background, factory settings, offline,
mmd_tools enabled for that process only), so poses cannot leak into each other.
"""
import argparse
import glob
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BLENDER = r"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"


def run_pose(pose_path, out_dir, work_dir):
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    cmd = [BLENDER, "-b", "--factory-startup", "--offline-mode", "--python-exit-code", "1",
           "--python", os.path.join(HERE, "oracle_blender.py"), "--", pose_path, out_dir, work_dir]
    p = subprocess.run(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    text = p.stdout.decode("utf-8", errors="replace")
    ok = p.returncode == 0 and "ORACLE OK" in text
    return ok, text


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "ref"))
    ap.add_argument("--work", default=os.path.join(HERE, "work"))
    ap.add_argument("--poses", default=os.path.join(HERE, "poses"))
    ap.add_argument("names", nargs="*")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    paths = sorted(glob.glob(os.path.join(a.poses, "*.pose.txt")))
    if a.names:
        paths = [p for p in paths if os.path.basename(p)[:-len(".pose.txt")] in a.names]
    failed = []
    for p in paths:
        ok, text = run_pose(p, a.out, a.work)
        line = next((l for l in text.splitlines() if l.startswith("ORACLE OK")), None)
        print(line if ok else "FAILED " + p)
        if not ok:
            print(text)
            failed.append(p)
    if failed or not paths:
        sys.exit(1)


if __name__ == "__main__":
    main()
