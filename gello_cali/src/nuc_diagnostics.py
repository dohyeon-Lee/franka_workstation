"""Read-only NUC sampler. No controller commands or hardware initialization.

Executed over SSH in the existing Polymetis Python environment. Pipe snapshots
use tee(2): the server's original stdout is never consumed or redirected.
"""
import array
import ctypes
import errno
import fcntl
import json
import os
from pathlib import Path
import signal
import termios
import time


def snapshot_pipe(path, max_bytes=65536):
    source = os.open(str(path), os.O_RDONLY | os.O_NONBLOCK)
    read_fd, write_fd = os.pipe2(os.O_NONBLOCK)
    try:
        pending = array.array('i', [0])
        fcntl.ioctl(source, termios.FIONREAD, pending, True)
        # Python 3.8 on this NUC does not expose this Linux fcntl constant.
        capacity = fcntl.fcntl(source, getattr(fcntl, 'F_GETPIPE_SZ', 1032))
        libc = ctypes.CDLL(None, use_errno=True)
        libc.tee.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_size_t, ctypes.c_uint]
        libc.tee.restype = ctypes.c_ssize_t
        count = libc.tee(source, write_fd, max_bytes, 2)  # SPLICE_F_NONBLOCK
        if count < 0:
            code = ctypes.get_errno()
            if code != errno.EAGAIN:
                raise OSError(code, os.strerror(code))
            count = 0
        content = os.read(read_fd, count) if count else b''
        return {'text': content.decode('utf-8', errors='replace'),
                'pending_bytes': pending[0], 'copied_bytes': len(content),
                'capacity_bytes': capacity, 'pipe_full': pending[0] >= capacity,
                'snapshot_truncated': pending[0] > len(content)}
    finally:
        os.close(source)
        os.close(read_fd)
        os.close(write_fd)


def server_pipes():
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():
            continue
        try:
            args = (process/'cmdline').read_bytes().split(b'\0')
            if not any(os.path.basename(arg) == b'run_server.py' for arg in args):
                continue
            for fd in (process/'fd').iterdir():
                try:
                    target = os.readlink(fd)
                    if not target.startswith('pipe:'):
                        continue
                    info = dict(line.split(':', 1) for line in
                                (process/'fdinfo'/fd.name).read_text().splitlines())
                    if int(info['flags'].strip(), 8) & os.O_ACCMODE == os.O_RDONLY:
                        yield process.name, fd, target
                except (OSError, KeyError, ValueError):
                    continue
        except OSError:
            continue


def sample_state(stub, pb, timeout):
    started = time.monotonic_ns()
    state = stub.GetRobotState(pb.Empty(), timeout=timeout)
    data = {'robot_timestamp_ns': state.timestamp.seconds * 1000000000 + state.timestamp.nanos,
            'rpc_duration_ns': time.monotonic_ns() - started}
    for key in ('joint_positions', 'joint_velocities', 'joint_torques_computed',
                'prev_joint_torques_computed', 'prev_joint_torques_computed_safened',
                'motor_torques_measured', 'motor_torques_external', 'motor_torques_desired'):
        data[key] = list(getattr(state, key))
    for key in ('prev_controller_latency_ms', 'prev_command_successful', 'error_code'):
        data[key] = getattr(state, key)
    return data


def main(settings):
    running = [True]
    def stop(*_):
        running[0] = False
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)

    def emit(kind, **data):
        print(json.dumps(dict(kind=kind, remote_wall_ns=time.time_ns(),
                              remote_monotonic_ns=time.monotonic_ns(), **data)), flush=True)

    # Importing generated stubs does not create a robot interface or controller.
    import grpc
    import polymetis_pb2 as pb
    import polymetis_pb2_grpc as rpc
    channel = grpc.insecure_channel('localhost:50051')
    stub = rpc.PolymetisControllerServerStub(channel)
    period = 1.0 / settings['nuc_state_hz']
    previous, next_pipes, next_error = {}, 0., 0.
    emit('nuc_started', state_hz=settings['nuc_state_hz'],
         clock_note='Remote monotonic clock is independent of workstation monotonic clock')
    try:
        while running[0]:
            begin = time.monotonic()
            try:
                emit('robot_state', **sample_state(stub, pb, settings['nuc_rpc_timeout_s']))
            except grpc.RpcError as exc:
                if begin >= next_error:
                    emit('nuc_state_unavailable', error=str(exc))
                    next_error = begin + 2.
            if begin >= next_pipes:
                found = False
                for pid, fd, pipe_id in server_pipes():
                    found = True
                    try:
                        snapshot = snapshot_pipe(fd)
                        key = (pid, fd.name, pipe_id)
                        if previous.get(key) != snapshot:
                            emit('controller_log_snapshot', server_pid=int(pid),
                                 fd=int(fd.name), pipe_id=pipe_id, **snapshot)
                            previous[key] = snapshot
                    except Exception as exc:
                        emit('controller_log_unavailable', server_pid=int(pid), error=str(exc))
                if not found:
                    emit('controller_logs_unavailable', error='No readable run_server.py log pipe found')
                next_pipes = begin + settings['nuc_log_interval_s']
            time.sleep(max(0., period - (time.monotonic() - begin)))
    finally:
        channel.close()
        emit('nuc_stopped')

