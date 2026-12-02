import subprocess
from subprocess import Popen
from threading import Lock, Thread
from time import sleep
from typing import Callable, IO, List, Optional

class LoggingShellProcess:
    """
    LoggingShellProcess
    ===================

    A utility to run a process and get its output as callbacks

    NOTES:
    Here we use 2 threads, one for stdout and stderr.
    This is because python has no non blocking reads of a stream,
      making it impossible to check stdout and stderr at the same time
    """

    def __init__(self, command: List[str], stdout_callback: Callable[[int, str], None], stderr_callback: Callable[[int, str], None]) -> None:
        self._running = True
        self._process = Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, bufsize=1)
        
        self.stdout_callback = stdout_callback

        self.pid = self._process.pid
        self._stdout_thread = Thread(target=self._thread, args=(self.pid, self._process.stdout, stdout_callback))
        self._stderr_thread = Thread(target=self._thread, args=(self.pid, self._process.stderr, stderr_callback))
        self._stdout_thread.start()
        self._stderr_thread.start()

    def poll(self) -> Optional[int]:
        if self._process is None:
            return None

        exit_code = self._process.poll()
        return exit_code

    def stop(self):
        self._process.kill()
        self._process.stdout.close()
        self._process.stderr.close()
        self._stdout_thread.join()
        self._stderr_thread.join()

    def _thread(self, pid: int, stream: IO[str], callback: Callable[[int, str], None]):
        try:
            for line in iter(stream.readline, b''):
                if line == '' or self.poll() is not None:
                    return;
                callback(pid, line)
        except ValueError:
            # This happend when trying to read when the stream is closed.
            # This only happens when we are shutting down so its an exception we can safely ignore.
            pass


class AutoRestartingShellProcess:
    """
    AutoRestartingShellProcess
    ==========================

    A utility that runs a process and restarts if it exits
    """
    
    def __init__(self, command: List[str], stdout_callback: Callable[[int, str], None], stderr_callback: Callable[[int, str], None]) -> None:
        self._command = command
        self._stdout_callback = stdout_callback
        self._stderr_callback = stderr_callback
        self._mutex = Lock()

    def run(self):
        with self._mutex:
            self._is_running = True
        self._thread = Thread(target=self._run_thread)
        self._thread.start()

    def stop(self):
        with self._mutex:
            self._is_running = False
        if self._thread is not None:
            self._thread.join()

    def _run_thread(self):
        self._process = self._start_process()

        while True:
            with self._mutex:
                if not self._is_running:
                    break
            sleep(0.1)

            exit_code = self._process.poll()
            if exit_code is not None:
                self._stdout_callback(self._process.pid, f"PROCESS DIED! PID: {self._process.pid} Exit Code: {exit_code} Command: {self._command}")
                self._stdout_callback(self._process.pid, "Restarting process...")
                self._process = self._start_process()

        self._stdout_callback(self._process.pid, f"Stop requested for PID: {self._process.pid} Command: {self._command}")
        self._process.stop()

    def _start_process(self) -> LoggingShellProcess:
        process = LoggingShellProcess(self._command, self._stdout_callback, self._stderr_callback)
        self._stdout_callback(process.pid, f"Started process PID: {process.pid} COMMAND: {self._command}")
        return process
        