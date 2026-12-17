#!/usr/bin/python3
"""Isolated, mount-guarded CarMaker/ROS recovery session for zjs."""
import argparse
import datetime
import os
from pathlib import Path
import stat
import subprocess
import sys


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def session_environment(release):
    # The same product directory has a different pathname inside the mount
    # namespace. Both ROS setup calls must use this release's underlay.
    env = {k: v for k, v in os.environ.items() if not k.startswith(('LD_', 'IPG_LICENSE_'))}
    env.update(AUTORACER_PROFILE='simulation', AUTORACER_SIMULATION_RELEASE=str(release))
    return env


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native-license', action='store_true')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    require(os.uname().nodename == 'b1-4090' and os.getuid() == 1019, 'Wrong host or user')
    for mount, uuid in {
        '/': '949b6394-fa35-46ba-9c41-97458382b75c',
        '/home': 'de5daf18-87f4-4c7c-ae84-9765bc3ae206',
        '/mnt/data8t': 'e871a520-fed0-4218-8422-bb738df1d2f8',
    }.items():
        fields = subprocess.check_output([
            'findmnt', '-n', '-M', mount, '-o', 'TARGET,SOURCE,FSTYPE,UUID,OPTIONS'
        ], text=True).split()
        require(len(fields) == 5 and fields[0] == mount and fields[2:4] == ['ext4', uuid]
                and 'rw' in fields[4].split(','), 'Mount identity/rw mismatch: ' + mount)
        device = Path('/dev/disk/by-uuid', uuid).stat()
        require(stat.S_ISBLK(device.st_mode) and device.st_rdev == Path(fields[1]).stat().st_rdev
                == Path(mount).stat().st_dev, 'Physical device mismatch: ' + mount)
    image = Path('/srv/zjs-dev/apps/ipg/releases/20261113T0848Z/runtime/opt/ipg')
    require(Path('/opt/ipg').resolve() == image, 'Unexpected active CarMaker release')
    ros = Path('/srv/zjs-dev/apps/ros/releases/humble-20261113')
    prefix = '/opt/ipg/carmaker/linux64-15.1/'
    release = Path(__file__).resolve().parent.parent
    mappings = {
        prefix + 'SimProject_TianmenRace': str(release / 'project'),
        prefix + 'autoracer_hooke': str(release / 'product'),
    }
    for destination, source in mappings.items():
        require(Path(source).is_dir(), 'Missing project: ' + source)
        require(Path(source).stat().st_uid == 1019, 'Unexpected project owner: ' + source)
    root = Path('/srv/zjs-dev/runtime/carmaker-recovery-20261113')
    var_tmp = root / 'var-tmp'
    var_tmp.mkdir(mode=0o700, exist_ok=True)
    lock_dir = var_tmp / 'IPG' / 'lock'
    lock_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
    run = root / ('session-' + datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    run.mkdir(mode=0o700)
    for directory in ['home', 'SimOutput', 'tempfiles', 'roslog']:
        (run / directory).mkdir(mode=0o700)
    env = session_environment(release)
    env.update(PYTHONDONTWRITEBYTECODE='1', HOME=str(run/'home'),
               ROS_LOG_DIR=str(run/'roslog'), ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='197',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', IPGHOME='/opt/ipg',
               CMAKE_PREFIX_PATH=str(ros/'dev/tree/usr'),
               CPATH=str(ros/'dev/tree/usr/include') + ':' + str(ros/'dev/tree/usr/include/x86_64-linux-gnu'),
               CM_MIGRATION_RUN=str(run),
               CM_COMPAT_RUN_ROOT=str(run/'compat-runs'),
               CM_COMPAT_LOCK_DIR=str(lock_dir),
               LD_LIBRARY_PATH='/opt/ipg/migration/bridge-libs:' + str(ros/'numeric-libs') + ':/srv/zjs-dev/runtime/carmaker-recovery-20261113/toolchain/usr/lib/x86_64-linux-gnu',
               PYTHONPATH=str(ros/'cli/tree/usr/lib/python3/dist-packages') + ':' + str(ros/'dependencies/tree/usr/lib/python3/dist-packages'),
               PATH=str(ros/'cli/tree/usr/bin') + ':/srv/zjs-dev/runtime/carmaker-recovery-20261113/toolchain/usr/bin:/usr/bin:/bin',
               __NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
               __VK_LAYER_NV_optimus='NVIDIA_only')
    cmd = ['/usr/bin/bwrap', '--die-with-parent', '--unshare-pid', '--unshare-ipc',
           '--ro-bind', '/', '/', '--dev-bind', '/dev', '/dev', '--proc', '/proc',
           '--tmpfs', '/dev/shm', '--tmpfs', '/tmp', '--tmpfs', '/opt',
           '--ro-bind', str(image), '/opt/ipg', '--ro-bind', str(ros/'tree/opt/ros'), '/opt/ros']
    # Hide both legacy staging areas inside the mount namespace.
    cmd += ['--tmpfs', '/home/zjs/dev', '--tmpfs', '/mnt/data8t/zjs/staging']
    cmd += ['--bind', str(var_tmp), '/var/tmp']
    cmd += ['--ro-bind', str(ros/'stdlib/tree/usr/lib/python3.10/distutils'), '/usr/lib/python3.10/distutils']
    cmd += ['--ro-bind', '/usr/lib/x86_64-linux-gnu', str(root/'host-lib-mount'),
            '--ro-bind', '/srv/zjs-dev/runtime/autoracer-20261216/lib-view', '/usr/lib/x86_64-linux-gnu']
    # License checks retain the real network namespace and hardware identities.
    if not args.native_license:
        cmd += ['--unshare-net']
    else:
        private = root / 'private/ipg/etc'
        for name in ['Licenses.dat', 'IPGLock.cfg']:
            file = private/name
            require(not file.is_symlink() and file.stat().st_uid == 1019
                    and stat.S_IMODE(file.stat().st_mode) == 0o600, 'Unsafe private license file')
            cmd += ['--ro-bind', str(file), '/opt/ipg/etc/' + name]
    if args.gui:
        require(os.environ.get('DISPLAY') == ':2', 'Expected zjs X11 DISPLAY=:2')
        require(os.environ.get('XAUTHORITY') == '/run/user/1019/gdm/Xauthority', 'Unexpected Xauthority')
        cmd += ['--ro-bind', '/tmp/.X11-unix', '/tmp/.X11-unix']
    for destination, source in mappings.items():
        if destination.endswith('/SimProject_TianmenRace'):
            # tmpfs supplies missing output mountpoints without changing the source project.
            cmd += ['--tmpfs', destination]
            for entry in sorted(Path(source).iterdir()):
                if entry.name in ['SimOutput', 'tempfiles']:
                    continue
                target = destination + '/' + entry.name
                if entry.is_symlink():
                    cmd += ['--symlink', os.readlink(entry), target]
                else:
                    cmd += ['--ro-bind', str(entry), target]
        else:
            cmd += ['--ro-bind', source, destination]
    cmd += ["--ro-bind", str(release / "source.sha256"),
            prefix + "SimProject_TianmenRace/AutoRacer.sha256"]
    import shutil
    tools = Path("/srv/zjs-dev/runtime/autoracer-20261216/tools")
    (run/"road_cache").mkdir()
    cmd += ["--bind",str(run/"road_cache"),prefix + "SimProject_TianmenRace/Movie/.road_cache"]
    if os.environ.get("AUTORACER_ENVELOPE")=="1":
        proxy=release/"host"/"OuterSkin.obj"
        shutil.copyfile(proxy,run/"OuterSkin.obj")
        cmd += ["--ro-bind",str(run/"OuterSkin.obj"),prefix+"SimProject_TianmenRace/Movie/3D/Vehicles/AutoracerLocalizationViz.obj"]
    cfg = "SimProject_TianmenRace/Data/Config"
    shutil.copytree(Path(mappings[prefix + "SimProject_TianmenRace"])/"Data/Config",run/"config")
    cmd += ["--bind",str(run/"config"),prefix + cfg,
            "--ro-bind",str(tools/"usr/bin"),"/usr/local/bin"]
    cmd += ['--bind', str(run), str(run),
            '--bind', str(run/'SimOutput'), prefix+'SimProject_TianmenRace/SimOutput',
            '--bind', str(run/'tempfiles'), prefix+'SimProject_TianmenRace/tempfiles',
            '--chdir', prefix+'SimProject_TianmenRace']
    command = args.command
    if command and command[0] == '--':
        command = command[1:]
    if not command:
        command = ['/bin/bash', '--noprofile', '--norc']
    script = ('source /opt/ipg/carmaker/linux64-15.1/autoracer_hooke/scripts/ros_env.sh || exit; '
              'exec "$@"')
    cmd += ['--', '/bin/bash', '--noprofile', '--norc', '-c', script, 'carmaker-session'] + command
    os.execvpe(cmd[0], cmd, env)


if __name__ == '__main__':
    main()
