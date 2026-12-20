"""Run a selected route while fresh RUN heartbeats arrive from the RViz panel."""
import os
import select
import shlex
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path


class SessionLog:
    def __init__(self, console, output):
        self.console, self.output = console, output

    def write(self, text):
        self.console.write(text)
        self.output.write(text)
        self.output.flush()

    def flush(self):
        self.console.flush()
        self.output.flush()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def ssh_command(remote):
    return [
        'ssh', '-i', os.path.expanduser(os.environ.get('JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
        '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
        '-o', 'IPQoS=none',
        '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
        os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson'), remote,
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


def jetson_ip():
    host = os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson')
    target = host.rsplit('@', 1)[-1]
    try:
        out = subprocess.check_output(['ssh', '-G', host], text=True, timeout=3)
        for line in out.splitlines():
            if line.lower().startswith('hostname '):
                target = line.split(None, 1)[1].strip()
                break
    except Exception:
        pass
    try:
        return socket.gethostbyname(target)
    except OSError:
        return target


def main():
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    motor = trial = udp = None
    udp_target = None
    udp_secret = None
    try:
        check = subprocess.run(trial_command('--validate-route --rviz-control'), stdin=subprocess.DEVNULL,
                               timeout=15)
        if check.returncode:
            return check.returncode
        motor = subprocess.Popen(
            ssh_command('bash ~/mecanum_ros2_usb/run_gamepad_host.sh --follow --udp'),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        trial = subprocess.Popen(trial_command('--rviz-control'), stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT)
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind(('0.0.0.0', 0))
        udp.setblocking(False)
        remote_ip = jetson_ip()
        buffers = {sys.stdin.fileno(): b'', motor.stdout.fileno(): b'', trial.stdout.fileno(): b''}
        # Require the first panel heartbeat before enabling the receiver.
        last_heartbeat = None
        startup = time.monotonic() + 2
        next_hello = 0.0
        udp_connected = False
        while True:
            now = time.monotonic()
            if last_heartbeat is None and now > startup:
                raise RuntimeError('Không nhận được tín hiệu từ RViz.')
            if last_heartbeat is not None and now - last_heartbeat > 1.2:
                raise RuntimeError('Mất tín hiệu RViz, đã dừng xe.')
            if udp_target is not None and not udp_connected and now >= next_hello:
                try:
                    udp.sendto(f'{udp_secret} HELLO'.encode(), udp_target)
                except OSError:
                    pass
                next_hello = now + 0.10
            watch_fds = list(buffers) + [udp.fileno()]
            readable, _, _ = select.select(watch_fds, [], [], .04)
            for fd in readable:
                if fd == udp.fileno():
                    try:
                        packet, addr = udp.recvfrom(1024)
                    except OSError:
                        continue
                    if udp_target is None or addr != udp_target:
                        continue
                    parts = packet.decode('ascii', errors='replace').split()
                    if len(parts) == 2 and parts[0] == 'POLL':
                        udp_connected = True
                        enabled = last_heartbeat is not None and (time.monotonic() - last_heartbeat) <= 1.2
                        try:
                            udp.sendto(f'{udp_secret} {parts[1]} {int(enabled)}'.encode(), udp_target)
                        except OSError:
                            pass
                    continue
                data = os.read(fd, 4096)
                if not data:
                    if fd == sys.stdin.fileno():
                        print('RViz đóng kênh điều khiển; kết thúc lượt.', flush=True)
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
                            print('RViz yêu cầu dừng lượt.', flush=True)
                            return 0
                        last_heartbeat = time.monotonic()
                    elif fd == motor.stdout.fileno() and line.startswith(b'UDP_READY '):
                        parts = line.decode('ascii', errors='replace').split()
                        if len(parts) == 3:
                            udp_target = (remote_ip, int(parts[1]))
                            udp_secret = parts[2]
                            next_hello = 0.0
                    elif fd == motor.stdout.fileno() and line.startswith(b'POLL '):
                        # Fallback if connected to legacy TCP-only receiver
                        token = int(line.split()[1])
                        enabled = last_heartbeat is not None and time.monotonic() - last_heartbeat <= 0.80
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
        # Immediately burst UDP stop packets before tearing down SSH/trial.
        if udp is not None and udp_target is not None and udp_secret is not None:
            for _ in range(3):
                try:
                    udp.sendto(f'{udp_secret} 0 0'.encode(), udp_target)
                except OSError:
                    pass
        if udp is not None:
            udp.close()
        stop(motor)
        stop(trial)


if __name__ == '__main__':
    directory = Path.home() / '.local/state/mecanum/nav2'
    directory.mkdir(parents=True, exist_ok=True)
    filename = directory / (datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.log')
    with filename.open('w', buffering=1) as output:
        sys.stdout = SessionLog(sys.stdout, output)
        sys.stderr = SessionLog(sys.stderr, output)
        print(f'Nhật ký lượt chạy: {filename}', flush=True)
        code = main()
        print(f'Lượt chạy kết thúc, mã {code}.', flush=True)
        raise SystemExit(code)
