import os
import sys


def preload_pangolin():
    library = "/usr/local/lib/libpango_python.so"
    preload = os.environ.get("LD_PRELOAD", "").split(":")
    if os.path.exists(library) and library not in preload:
        os.environ["LD_PRELOAD"] = ":".join([library] + [p for p in preload if p])
        os.execv(sys.executable, [sys.executable] + sys.argv)
