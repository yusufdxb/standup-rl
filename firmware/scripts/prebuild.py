# PlatformIO pre-build: firmware version from git and gzip of the dashboard.
import gzip
import os
import subprocess

Import("env")  # noqa: F821

root = env.subst("$PROJECT_DIR")  # noqa: F821


def git_version():
    try:
        return subprocess.check_output(["git", "describe", "--always", "--dirty", "--tags", "--match", "v[0-9]*"], cwd=root,
                                       stderr=subprocess.DEVNULL, text=True).strip()
    except Exception:
        return "nogit"


ver = os.environ.get("STANDUP_FW_VERSION") or "0.1.0+" + git_version()
env.Append(CPPDEFINES=[("FW_VERSION", env.StringifyMacro(ver))])  # noqa: F821
src = os.path.join(root, "web", "index.html")
dst = src + ".gz"
with open(src, "rb") as f:
    data = f.read()
with open(dst, "wb") as f:
    f.write(gzip.compress(data, compresslevel=9, mtime=0))
print(f"[prebuild] FW_VERSION={ver} dashboard {len(data)} -> {os.path.getsize(dst)} bytes gz")
