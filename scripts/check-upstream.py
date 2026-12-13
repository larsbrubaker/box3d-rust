"""Compare Studio with a fetched Box3D revision without changing the reference checkout."""
import re
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]


def git(*args):
    return subprocess.check_output(["git", "-C", root / "box3d-cpp-reference", *args], text=True)

target = sys.argv[1] if len(sys.argv) > 1 else "FETCH_HEAD"
revision = git("rev-parse", "--verify", "--end-of-options", target + "^{commit}").strip()
catalog = (root / "demo/native/src/catalog.rs").read_text()
groups, scenes = catalog.split("pub const SCENES:")
names = re.findall(r'"([^"]+)"', groups.split("pub const GROUPS:")[1])
entries = scenes.split("= &[", 1)[1].split("\n];")[0].split("\n    &[")[1:]
assert len(names) == len(entries)
available = {(category, name) for category, block in zip(names, entries)
             for name in re.findall(r'\(\s*"([^"]+)"\s*,', block)}
upstream = set()
for path in git("ls-tree", "-r", "--name-only", revision, "samples").splitlines():
    if not path.endswith(".cpp"):
        continue
    source = git("show", revision + ":" + path)
    source = re.sub(r'/\*.*?\*/|//[^\n]*', '', source, flags=re.S)
    source = re.sub(r'^\s*#if\s+0\b.*?^\s*#endif', '', source, flags=re.M | re.S)
    upstream.update(re.findall(r'Register(?:Sample|Replay)\s*\(\s*"([^"]+)"\s*,\s*"([^"]+)"', source))
print(git("log", "--oneline", "HEAD.." + revision, "--", "include", "src", "shared", "samples"))
print(revision, len(upstream), "registrations,", len(available), "Studio entries")
for category, name in sorted(upstream - available):
    print("Missing or renamed:", category, "/", name)
for category, name in sorted(available - upstream):
    print("Studio only:", category, "/", name)
sys.exit(bool(upstream - available))
