"""Run a selected route while fresh RUN heartbeats arrive from the RViz panel."""
import os
import select
import shlex
import signal
import subprocess
import sys
import time


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def ssh_command(remote):
    return [
        'ssh', '-i', os.path.expanduser(os.environ.get('JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
        '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
        '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
        os.environ.get('JETSON_SSH_HOST', 'trong@192.168.1.112'), remote,
    ]


def trial_command(option=''):
    script = 'source /opt/ros/humble/setup.bash && exec python3 /results/follow_selected.py ' + option
    return ssh_command('docker exec -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml '
                       'lidar-ros bash -c ' + shlex.quote(script))


def stop(process):
    if process is None:
        return
    if process.stdin is not None:
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
    try:
        process.wait(timeout=1)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    motor = trial = None
    try:
        check = subprocess.run(trial_command('--validate-route'), stdin=subprocess.DEVNULL,
                               timeout=15)
        if check.returncode:
            return check.returncode
        motor = subprocess.Popen(
            ssh_command('bash ~/mecanum_ros2_usb/run_gamepad_host.sh --follow'),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        trial = subprocess.Popen(trial_command('--rviz-control'), stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT)
        buffers = {sys.stdin.fileno(): b'', motor.stdout.fileno(): b'', trial.stdout.fileno(): b''}
        # Require the first panel heartbeat before enabling the receiver.
        last_heartbeat = None
        startup = time.monotonic() + 2
        while True:
            now = time.monotonic()
            if last_heartbeat is None and now > startup:
                raise RuntimeError('Không nhận được tín hiệu từ RViz.')
            if last_heartbeat is not None and now-last_heartbeat > .35:
                raise RuntimeError('Mất tín hiệu RViz, đã dừng xe.')
            readable, _, _ = select.select(list(buffers), [], [], .05)
            for fd in readable:
                data = os.read(fd, 4096)
                if not data:
                    if fd == sys.stdin.fileno():
                        return 0
                    buffers.pop(fd)
                    continue
                buffers[fd] += data
                if len(buffers[fd]) > 65536:
                    raise RuntimeError('Dữ liệu điều khiển không hợp lệ.')
                while b'\n' in buffers[fd]:
                    line, buffers[fd] = buffers[fd].split(b'\n', 1)
                    if fd == sys.stdin.fileno():
                        if line != b'RUN':
                            return 0
                        last_heartbeat = time.monotonic()
                    elif fd == motor.stdout.fileno() and line.startswith(b'POLL '):
                        token = int(line.split()[1])
                        enabled = last_heartbeat is not None and time.monotonic()-last_heartbeat <= .35
                        motor.stdin.write(f'{token} {int(enabled)} 0 0 0\n'.encode())
                        motor.stdin.flush()
                    else:
                        print(line.decode(errors='replace'), flush=True)
            if trial.poll() is not None and trial.stdout.fileno() not in buffers:
                return trial.returncode
            if motor.poll() is not None:
                raise RuntimeError('Kết nối tầng động cơ đã kết thúc.')
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
        print(str(error), flush=True)
        return 1
    finally:
        # Stop the motor receiver before waiting for the route action to finish.
        stop(motor)
        stop(trial)


if __name__ == '__main__':
    raise SystemExit(main())
