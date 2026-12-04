"""Regenerate the physics reference (ref_physics/, ref_nophysics/, ref_physics_variants/).

    python -I build_physics_ref.py [--jobs N] [--variants primary,hz60,...] [--motions m0_settle,...]
                                   [--dest DIR] [--rig rig.blend]

1. One Blender process imports the PMX with physics and runs mmd_tools' Build Rig at the rest
   pose, saving work_physics/rig_built.blend (skipped with --rig).
2. For every motion in motions/ and every variant, a fresh Blender process loads that rig (the
   no-physics runs import the model without physics), imports the motion as a VMD, applies the
   variant's world settings and steps every frame from the start. Runs go N at a time.

Outputs (under --dest, default this folder):
  ref_physics/<motion>.f<frame>.bones.txt                  variant "primary"
  ref_nophysics/<motion>.f<frame>.bones.txt                physics not built
  ref_physics_variants/<variant>/<motion>.f<frame>.bones.txt   the sensitivity variants
  work_physics/<variant>/   VMDs, <motion>.diag.json, per-frame traces (.f32), logs
See README.md, "Physics reference".
"""
import argparse
import concurrent.futures
import glob
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BLENDER = r"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"
ALL_VARIANTS = ["nophysics", "primary", "hz60", "hz300", "spring2"]


def blender(args, log_path, tmp):
    # Blender's own temporary and crash files go to work_physics/tmp, not the user's %TEMP%.
    os.makedirs(tmp, exist_ok=True)
    env = dict(os.environ, PYTHONUNBUFFERED="1", TEMP=tmp, TMP=tmp)
    cmd = [BLENDER, "-b", "--factory-startup", "--offline-mode", "--python-exit-code", "1",
           "--python", os.path.join(HERE, "physics_blender.py"), "--"] + args
    t = time.time()
    p = subprocess.run(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    text = p.stdout.decode("utf-8", errors="replace")
    with open(log_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return p.returncode, text, time.time() - t


def out_dir(dest, variant):
    if variant == "primary":
        return os.path.join(dest, "ref_physics")
    if variant == "nophysics":
        return os.path.join(dest, "ref_nophysics")
    return os.path.join(dest, "ref_physics_variants", variant)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=12)  # each Blender peaks at about 1.4 GB
    ap.add_argument("--variants", default="nophysics,primary,hz60,hz300,spring2")
    ap.add_argument("--motions", default="")
    ap.add_argument("--dest", default=HERE)
    ap.add_argument("--rig", default="")
    ap.add_argument("--extra", default="", help="extra arguments for every physics run, e.g. '--restart 20'")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    t0 = time.time()
    variants = [v for v in a.variants.split(",") if v]
    for v in variants:
        if v not in ALL_VARIANTS:
            sys.exit("unknown variant " + v)
    motions = sorted(glob.glob(os.path.join(HERE, "motions", "*.motion.txt")))
    if a.motions:
        want = set(a.motions.split(","))
        motions = [m for m in motions if os.path.basename(m)[:-len(".motion.txt")] in want]
    work = os.path.join(a.dest, "work_physics")
    os.makedirs(work, exist_ok=True)

    rig = a.rig
    if not rig and any(v != "nophysics" for v in variants):
        rig = os.path.join(work, "rig_built.blend")
        code, text, sec = blender(["build-rig", rig, os.path.join(work, "rig_setup.json")], os.path.join(work, "rig_build.log"), os.path.join(work, "tmp"))
        line = next((l for l in text.splitlines() if l.startswith("RIG OK")), None)
        print("%s (%.0f s)" % (line or "RIG BUILD FAILED", sec), flush=True)
        if code != 0 or not line:
            print(text)
            sys.exit(1)

    tasks = []
    for v in variants:
        for m in motions:
            name = os.path.basename(m)[:-len(".motion.txt")]
            wd = os.path.join(work, v)
            os.makedirs(wd, exist_ok=True)
            args = ["run", m, out_dir(a.dest, v), wd, v]
            if v != "nophysics":
                args += ["--rig", rig] + a.extra.split()
            tasks.append((v, name, args, os.path.join(wd, name + ".log")))

    failed = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
        futs = {ex.submit(blender, args, log, os.path.join(work, "tmp")): (v, name, log) for v, name, args, log in tasks}
        for fu in concurrent.futures.as_completed(futs):
            v, name, log = futs[fu]
            code, text, sec = fu.result()
            ok = code == 0 and "PHYSICS OK" in text
            cyc = sum(1 for l in text.splitlines() if "cycle" in l.lower())
            print("%-6s %-9s %-13s %5.0f s%s" % ("ok" if ok else "FAILED", v, name, sec,
                                                  "  (%d log lines mention a dependency cycle)" % cyc if cyc else ""), flush=True)
            if not ok:
                failed.append((v, name, log))
    for v, name, log in failed:
        print("---- log of failed run %s %s: %s" % (v, name, log))
        print(open(log, encoding="utf-8").read()[-4000:])
    # Blender leaves an empty temp folder behind when the script exits early (see physics_blender.py)
    tmp = os.path.join(work, "tmp")
    for d in [os.path.join(tmp, x) for x in os.listdir(tmp)] + [tmp]:
        if os.path.isdir(d) and not os.listdir(d):
            os.rmdir(d)
    print("total %.0f s" % (time.time() - t0))
    if failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
