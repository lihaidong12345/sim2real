"""宿主形态平台的后台进程管理（Windows）。start_host.sh 和 stop_host.sh 调用这里的子命令。

后端在独立的后台控制台里运行，不占窗口。停止时先向这个控制台发送 Ctrl+Break，等同于在那个窗口里
按下这个键：后端收到后执行自己的退出流程（uvicorn 在 Windows 上响应这个信号），停掉正在运行的任务、
关闭会话。超过等待时间还没有退出，才强制结束同一控制台里的全部进程。

用 Ctrl+Break 而不用 Ctrl+C：「忽略 Ctrl+C」的设置会被子进程继承，从某些程序里启动时后端收不到 Ctrl+C；
Ctrl+Break 不受这个设置影响。

用法：
    python hostproc.py start --cwd 目录 --out 文件 --err 文件 --pid 文件 -- 命令 [参数...]
    python hostproc.py status --pid 文件        退出码 0 = 运行中，1 = 已停止
    python hostproc.py stop --pid 文件 [--timeout 秒]
"""
import argparse
import ctypes
import os
import subprocess
import sys
import time
from ctypes import wintypes

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)

SYNCHRONIZE = 0x00100000
PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
PROCESS_TERMINATE = 0x0001
CTRL_BREAK_EVENT = 1
SW_HIDE = 0

kernel32.OpenProcess.restype = wintypes.HANDLE
kernel32.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
kernel32.QueryFullProcessImageNameW.argtypes = (wintypes.HANDLE, wintypes.DWORD, wintypes.LPWSTR,
                                               ctypes.POINTER(wintypes.DWORD))
kernel32.WaitForSingleObject.argtypes = (wintypes.HANDLE, wintypes.DWORD)
kernel32.TerminateProcess.argtypes = (wintypes.HANDLE, wintypes.UINT)
kernel32.CloseHandle.argtypes = (wintypes.HANDLE,)


def image_path(pid):
    """进程对应的程序路径；进程已经不存在时返回 None。"""
    handle = kernel32.OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
    if not handle:
        return None
    try:
        size = wintypes.DWORD(1024)
        buffer = ctypes.create_unicode_buffer(size.value)
        if not kernel32.QueryFullProcessImageNameW(handle, 0, buffer, ctypes.byref(size)):
            return None
        return buffer.value
    finally:
        kernel32.CloseHandle(handle)


def read_pid_file(path):
    """进程记录文件里存着两行：进程号，程序路径。"""
    try:
        with open(path, encoding="ascii") as f:
            pid, exe = f.read().split("\n", 1)
    except (OSError, ValueError):
        return None
    return int(pid), exe.strip()


def same_path(a, b):
    return os.path.normcase(os.path.normpath(a)) == os.path.normcase(os.path.normpath(b))


def tracked_process(pid_file):
    """进程记录指向的进程还在运行时返回它的进程号，否则返回 None。进程号被别的程序占用时也算已经停止。"""
    entry = read_pid_file(pid_file)
    if entry is None:
        return None
    pid, exe = entry
    image = image_path(pid)
    if image is None or not same_path(image, exe):
        return None
    return pid


def run_hidden(args):
    """在后台运行一个子命令，不弹窗口。返回它的退出码。"""
    return subprocess.run([sys.executable, __file__, *args], creationflags=subprocess.CREATE_NO_WINDOW,
                          stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode


def console_pids(pid):
    """与进程号 pid 共用同一个控制台的进程（不含查询进程自己）。控制台已经不存在时返回空列表。"""
    out = subprocess.run([sys.executable, __file__, "_console-pids", str(pid)],
                         creationflags=subprocess.CREATE_NO_WINDOW, stdin=subprocess.DEVNULL,
                         capture_output=True, text=True)
    return [int(p) for p in out.stdout.split()]


def kill(pid):
    handle = kernel32.OpenProcess(PROCESS_TERMINATE, False, pid)
    if not handle:
        return
    try:
        kernel32.TerminateProcess(handle, 1)
    finally:
        kernel32.CloseHandle(handle)


def start(args):
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = SW_HIDE
    # 独立的控制台（隐藏窗口）。只把日志文件的句柄传给后端，启动方的其他句柄不传过去：
    # 否则调用启动脚本的一方会一直等这些句柄关闭
    with open(os.devnull, "rb") as null_in, open(args.out, "wb") as out, open(args.err, "wb") as err:
        proc = subprocess.Popen(args.cmd_line, cwd=args.cwd, stdin=null_in, stdout=out, stderr=err,
                                creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=startup,
                                close_fds=True)
    with open(args.pid, "w", encoding="ascii", newline="\n") as f:
        f.write(f"{proc.pid}\n{image_path(proc.pid) or ''}\n")
    print(proc.pid)


def status(args):
    running = tracked_process(args.pid) is not None
    print("运行中" if running else "已停止")
    return 0 if running else 1


def stop(args):
    pid = tracked_process(args.pid)
    if pid is None:
        print("后端已经停止")
        return 0
    handle = kernel32.OpenProcess(SYNCHRONIZE, False, pid)
    # 发送信号的进程自己也在那个控制台里，会被同一个信号结束，所以放在一个子进程里发
    run_hidden(["_send-break", str(pid)])
    if kernel32.WaitForSingleObject(handle, int(args.timeout * 1000)) == 0:  # WAIT_OBJECT_0
        kernel32.CloseHandle(handle)
        print("后端已正常退出")
        code = 0
    else:
        kernel32.CloseHandle(handle)
        for other in console_pids(pid) or [pid]:
            kill(other)
        print(f"后端在 {args.timeout:g} 秒内没有退出，已强制结束")
        code = 2
    try:
        os.remove(args.pid)
    except OSError:
        pass
    return code


def _send_break(pid):
    """子进程：进入目标进程的控制台，发送 Ctrl+Break，然后退出。"""
    kernel32.FreeConsole()
    if not kernel32.AttachConsole(pid):
        return 3
    kernel32.SetConsoleCtrlHandler(None, True)
    if not kernel32.GenerateConsoleCtrlEvent(CTRL_BREAK_EVENT, 0):
        return 4
    time.sleep(0.5)
    return 0


def _console_pids(pid):
    """子进程：列出目标进程所在控制台里的全部进程号。"""
    kernel32.FreeConsole()
    if not kernel32.AttachConsole(pid):
        return 3
    buffer = (wintypes.DWORD * 512)()
    count = kernel32.GetConsoleProcessList(buffer, len(buffer))
    kernel32.FreeConsole()
    print(" ".join(str(p) for p in buffer[:count] if p != os.getpid()))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="宿主形态平台的后台进程管理")
    commands = parser.add_subparsers(dest="verb", required=True)

    p = commands.add_parser("start", help="在后台控制台里启动一个命令")
    p.add_argument("--cwd", required=True)
    p.add_argument("--out", required=True, help="标准输出写入的文件")
    p.add_argument("--err", required=True, help="标准错误写入的文件")
    p.add_argument("--pid", required=True, help="进程记录文件")
    p.add_argument("cmd_line", nargs=argparse.REMAINDER)
    p.set_defaults(run=start)

    p = commands.add_parser("status", help="查询是否还在运行")
    p.add_argument("--pid", required=True)
    p.set_defaults(run=status)

    p = commands.add_parser("stop", help="先发送 Ctrl+Break，超时后强制结束")
    p.add_argument("--pid", required=True)
    p.add_argument("--timeout", type=float, default=30.0)
    p.set_defaults(run=stop)

    p = commands.add_parser("_send-break")
    p.add_argument("pid", type=int)
    p.set_defaults(run=lambda a: _send_break(a.pid))

    p = commands.add_parser("_console-pids")
    p.add_argument("pid", type=int)
    p.set_defaults(run=lambda a: _console_pids(a.pid))

    args = parser.parse_args(argv)
    if args.verb == "start":
        # argparse 会保留 "--"；去掉它才是要启动的命令
        args.cmd_line = args.cmd_line[1:] if args.cmd_line[:1] == ["--"] else args.cmd_line
        if not args.cmd_line:
            parser.error("start 需要用 -- 给出要启动的命令")
    return args.run(args) or 0


if __name__ == "__main__":
    sys.exit(main())
