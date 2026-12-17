"""RC adapter fixtures. Source the same private library as the product."""
from pathlib import Path
import re
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[5]
ADAPTER = ROOT / "scripts/lib/rc/adapter.bash"
# ament launches each test from the package build directory.
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def entry_source():
    """Expand the library's own imports for static checks of process and device boundaries."""
    return re.sub(
        r'^source "\$\{PRODUCT_ROOT\}/scripts/lib/rc/([a-z_]+\.bash)"$',
        lambda match: (ADAPTER.parent / match[1]).read_text(),
        ADAPTER.read_text(),
        flags=re.MULTILINE,
    )


def run_adapter(body, *args, cwd=ROOT, timeout=10, stdin=subprocess.DEVNULL, preserve_traps=False):
    """Run a fixture against the real functions without inherited RC overrides."""
    # Session fixtures can use synthetic process IDs. Only the signal test runs real cleanup.
    reset = "" if preserve_traps else "trap - EXIT INT TERM HUP\n"
    command = 'source "$0"\n' + reset + body
    return subprocess.run(
        ["bash", "-c", command, str(ADAPTER), *args], stdin=stdin,
        text=True, capture_output=True, timeout=timeout, cwd=cwd,
        env={"HOME": str(cwd), "PATH": "/usr/bin:/bin", "LANG": "C.UTF-8",
             "PYTHONDONTWRITEBYTECODE": "1", "USER": "autoracer"},
    )
