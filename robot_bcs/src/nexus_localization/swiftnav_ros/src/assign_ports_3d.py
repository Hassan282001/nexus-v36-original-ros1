#!/usr/bin/env python

import signal
from threading import Lock
from time import sleep
from typing import List

from auto_restarting_process import AutoRestartingShellProcess

commands: List[str] = [
	["/usr/bin/socat", "-dd", "pty,link=/tmp/virtualcom0,raw", "tcp:85.85.85.60:55555"],
	["/usr/bin/socat", "-dd", "pty,link=/tmp/virtualcom1,raw", "tcp:85.85.85.61:55555"],
	["/usr/bin/socat", "-dd", "pty,link=/tmp/virtualcom2,raw", "tcp:85.85.85.62:55555"]
]
is_running: bool = True

def on_sigint(a, b):
	global is_running
	is_running = False

log_mutex = Lock()
def on_stdout(pid: int, message: str):
	with log_mutex:
		print(f"[stdout, pid: {pid}]: {message}")

def on_stderr(pid: int, message: str):
	with log_mutex:
		print(f"[stderr, pid: {pid}]: {message}")

def main():
	signal.signal(signal.SIGINT, on_sigint)

	processes: List[AutoRestartingShellProcess] = []
	for command in commands:
		process = AutoRestartingShellProcess(command, on_stdout, on_stderr)
		process.run()
		processes.append(process)
	
	while is_running:
		sleep(0.2)

	for process in processes:
		process.stop()
	
if __name__ == '__main__':
	main()