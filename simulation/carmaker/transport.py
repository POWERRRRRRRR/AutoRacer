"""Deploy only the selected content-addressed diagnostic files to a new private directory."""

import shlex
from autoracer.simulation import SOCKET


BOOT = """import os, sys, tempfile, json, hashlib, pwd
from pathlib import Path
if os.uname().nodename != 'b1-4090' or os.getuid()!=1019 or pwd.getpwuid(os.getuid()).pw_name!='zjs':
    raise SystemExit('Wrong host or user')
os.umask(0o077)
payload = sys.stdin.buffer.readline(500000 if sys.argv[2]=='rc' else 12000000)
if hashlib.sha256(payload).hexdigest()!=sys.argv[1]:
    raise SystemExit('Mismatched package')
base = Path(tempfile.mkdtemp(prefix='autoracer-'+sys.argv[2]+'.',dir='/srv/zjs-dev/runtime'))
print('PACKAGE',base.name,flush=True)
for name, value in json.loads(payload).items():
    if (base/name).resolve().parent not in (base,base/'autoracer_rc_adapter'):
        raise SystemExit('Bad input')
    (base/name).parent.mkdir(exist_ok=True)
    (base/name).write_bytes(bytes.fromhex(value))
os.execv('/usr/bin/python3',['python3','-I','-B','-u',str(base/'plant.py')])
"""


def _connection():
    return [
        "ssh",
        "-F",
        "/dev/null",
        "-T",
        "-o",
        "ProxyCommand=false",
        "-o",
        "BatchMode=yes",
        "-S",
        str(SOCKET),
        "b1",
    ]


def launch(kind, bundle):
    if kind not in ("pix", "rc"):
        raise ValueError("unknown trial")
    return _connection() + [
        "python3 -I -B -u -c " + shlex.quote(BOOT) + " " + bundle + " " + kind,
    ]


def pandar_profile():
    """The reference release supplies only the pinned beam data, never executable code."""
    read = """import os, sys, pwd
from pathlib import Path
if os.uname().nodename != 'b1-4090' or os.getuid()!=1019 or pwd.getpwuid(os.getuid()).pw_name!='zjs':
    raise SystemExit('Wrong host or user')
path = Path('/srv/zjs-dev/runtime/autoracer-20261216/release-b450b1ad5fd98106/project/Data/Sensor/LidarRSI_Pandar40')
if path.is_symlink() or not path.is_file() or path.stat().st_size != 1902100:
    raise SystemExit('Missing Plan 5 Pandar40P profile')
sys.stdout.buffer.write(path.read_bytes())
"""
    return _connection() + ["python3 -I -B -c " + shlex.quote(read)]


# Code, frozen assets and one pinned x86 dependency. Never unpack a client
# path before checking the complete upload and containment of each entry.
LIVE_BOOT = """import hashlib, os, sys, tempfile, shutil, zipfile, pwd
from pathlib import Path
if os.uname().nodename!='b1-4090' or os.getuid()!=1019 or pwd.getpwuid(1019).pw_name!='zjs':
    raise SystemExit('Wrong host or user')
os.umask(0o077)
root=Path(tempfile.mkdtemp(prefix='autoracer-live.',dir='/srv/zjs-dev/runtime'))
print('SESSION',root.name,flush=True)
package=root/'package.zip'
h=hashlib.sha256()
with package.open('xb') as output:
    while chunk:=sys.stdin.buffer.read(1048576):
        h.update(chunk)
        output.write(chunk)
if h.hexdigest()!=sys.argv[1]:
    raise SystemExit('Bad deployment digest')
with zipfile.ZipFile(package) as archive:
    for member in archive.infolist():
        path=root/member.filename
        if root not in path.resolve().parents or path.exists():
            raise SystemExit('Unexpected payload path')
        archive.extract(member,root)
package.unlink()
with zipfile.ZipFile(root/'scipy.whl') as wheel:
    wheel.extractall(root/'wheel')
os.chdir(root/'code')
ros=Path('/srv/zjs-dev/apps/ros/releases/humble-20261113')
paths=[root/'wheel',ros/'cli/tree/usr/lib/python3/dist-packages',ros/'dependencies/tree/usr/lib/python3/dist-packages']
env=dict(PATH='/usr/bin:/bin',HOME=str(root),TMPDIR=str(root),LANG='C.UTF-8',USER='zjs',
         LD_LIBRARY_PATH=str(ros/'numeric-libs'),PYTHONNOUSERSITE='1',PYTHONPATH=':'.join(map(str,paths)),
         OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS=str(min(32,len(os.sched_getaffinity(0)))),OMP_WAIT_POLICY='PASSIVE')
os.execve('/usr/bin/python3',['python3','-B','-u','-m','simulation.carmaker.pix_server'],env)
"""


def sensors(sha):
    return _connection() + ["python3 -I -B -u -c " + shlex.quote(LIVE_BOOT) + " " + sha]


def results(session):
    import re

    if not re.fullmatch(r"autoracer-live\.[a-z0-9_]{8}", session):
        raise ValueError("invalid sensor session")
    return _connection() + ["cat /srv/zjs-dev/runtime/" + session + "/session.zip"]
