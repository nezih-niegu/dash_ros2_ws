"""Make the student version of the project packages.

Every block
    // >>> SOLUTION            (or  # >>> SOLUTION in Python)
    ...reference code...
    // <<< SOLUTION
    // STUB: <code that compiles>
is replaced by
    // TODO(student): <project> -- see docs/<guide>
    <code that compiles>
so the workspace still builds and the tests show what is missing.

    python3 tools/make_student.py <workspace> <output_dir>
"""
import re
import shutil
import sys
from pathlib import Path

PKGS = ["dashgo_ctrl_lib", "dashgo_head", "dashgo_head_controller", "dashgo_nav"]
GUIDE = {"pid": "P1", "kalman": "P3", "vff": "P5", "pure_pursuit": "P7", "hybrid": "P6",
         "head_tracker": "P3/P4", "target_estimator": "P3", "head_tracking_controller": "P2",
         "vff_node": "P5", "bumpgo_fsm": "P6", "path_follower": "P7", "patrol_bt": "P8x",
         "bt_nodes": "P8x", "visual_servo": "P8", "object_localizer": "P8", "servo_bt": "P8"}

pat = re.compile(r"^(?P<ind>[ \t]*)(?P<c>//|#) >>> SOLUTION\n.*?^[ \t]*(?P=c) <<< SOLUTION\n"
                 r"[ \t]*(?P=c) STUB: (?P<stub>[^\n]*)\n", re.S | re.M)


def strip(text, stem):
    def rep(m):
        ind, c = m.group("ind"), m.group("c")
        tag = GUIDE.get(stem, "the guide")
        return f"{ind}{c} TODO(student) [{tag}]: write this part, the tests tell you what it must do\n{ind}{m.group('stub')}\n"
    out, n = pat.subn(rep, text)
    return out, n


def main(ws, out):
    ws, out = Path(ws), Path(out)
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(ws, out, ignore=shutil.ignore_patterns("build", "install", "log", "__pycache__"))
    total = 0
    for pkg in PKGS:
        for f in (out / "src" / pkg).rglob("*"):
            if f.suffix in (".hpp", ".cpp", ".py") and f.is_file():
                t, n = strip(f.read_text(), f.stem)
                if n:
                    f.write_text(t)
                    total += n
                    print(f"{f.relative_to(out)}: {n} block(s)")
    print(f"{total} solution blocks replaced")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
