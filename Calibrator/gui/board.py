"""Serial link to the calibrator firmware. Linux, standard library only."""
import collections
import glob
import json
import os
import queue
import select
import termios
import threading
import time

FIRMWARE_VERSION = 2
USB_ID = ("0483", "5740")      # running firmware
DFU_ID = ("0483", "df11")      # held in boot mode


class BoardError(Exception):
    """Something the person can act on; the text is shown as is."""


class Stopped(BoardError):
    pass


def _usb_ids():
    for d in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        try:
            yield (open(d).read().strip(), open(d.replace("idVendor", "idProduct")).read().strip())
        except OSError:
            pass


def find_port():
    for tty in sorted(glob.glob("/sys/class/tty/ttyACM*")):
        base = os.path.realpath(tty + "/device/..")
        try:
            ids = tuple(open(f"{base}/{n}").read().strip() for n in ("idVendor", "idProduct"))
        except OSError:
            continue
        if ids == USB_ID:
            return "/dev/" + os.path.basename(tty)
    return None


def in_boot_mode():
    return DFU_ID in _usb_ids()


class SerialPort:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            a = termios.tcgetattr(self.fd)
            a[0] = a[1] = a[3] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
        except Exception:
            os.close(self.fd)
            raise

    def read(self):
        """Bytes, b'' if nothing came, OSError once the board is gone."""
        if not select.select([self.fd], [], [], 0.1)[0]:
            return b""
        data = os.read(self.fd, 4096)
        if not data:
            raise OSError("port closed")
        return data

    def write(self, data):
        os.write(self.fd, data)

    def close(self):
        os.close(self.fd)


class Board:
    """Keeps the port open (reopening it after a restart) and sorts lines."""

    def __init__(self, opener=None):
        self._opener = opener or self._open_usb
        self._port = None
        self._lock = threading.Lock()
        self._events = queue.Queue()
        self.log = collections.deque(maxlen=600)
        self.log_count = 0
        self.stop_flag = threading.Event()
        self._closing = False
        threading.Thread(target=self._run, daemon=True).start()

    @staticmethod
    def _open_usb():
        path = find_port()
        return SerialPort(path) if path else None

    @property
    def connected(self):
        return self._port is not None

    def close(self):
        self._closing = True

    def _note(self, line):
        self.log.append(line)
        self.log_count += 1

    def _run(self):
        buf = b""
        while not self._closing:
            if self._port is None:
                try:
                    port = self._opener()
                except OSError as e:
                    port = None
                    self._note(f"[cannot open the port: {e.strerror}]")
                    time.sleep(2)
                if port is None:
                    time.sleep(0.3)
                    continue
                buf = b""
                self._port = port
                self._note("[board connected]")
            try:
                buf += self._port.read()
            except OSError:
                with self._lock:
                    port, self._port = self._port, None
                try:
                    port.close()
                except OSError:
                    pass
                self._note("[board disconnected]")
                self._events.put({"t": "gone"})
                continue
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("@"):
                    try:
                        self._events.put(json.loads(line[1:]))
                    except ValueError:
                        self._note(line)
                elif line:
                    self._note(line)

    def send(self, cmd):
        with self._lock:
            if self._port is None:
                raise BoardError("The board is not connected.")
            try:
                self._port.write((cmd + "\n").encode())
            except OSError:
                raise BoardError("The board stopped answering.")

    def ask(self, cmd, until, timeout, on_event=None, stoppable=True):
        """Send cmd and return the first event `until` accepts."""
        while not self._events.empty():
            self._events.get_nowait()
        if stoppable and self.stop_flag.is_set():
            raise Stopped("Stopped.")
        self.send(cmd)
        end = time.monotonic() + timeout
        while True:
            if stoppable and self.stop_flag.is_set():
                raise Stopped("Stopped.")
            try:
                ev = self._events.get(timeout=0.05)
            except queue.Empty:
                if time.monotonic() > end:
                    raise BoardError(f"The board did not finish “{cmd}” in time.")
                continue
            if ev["t"] == "gone":
                raise BoardError("The board disconnected or lost power.")
            if on_event:
                on_event(ev)
            if until(ev):
                return ev

    def command(self, cmd, name, timeout, on_event=None):
        """Run a command that ends with {"t":"done","cmd":name}; returns ok."""
        return self.ask(cmd, lambda e: e["t"] == "done" and e.get("cmd") == name, timeout, on_event)["ok"]

    def info(self):
        return self.ask("J", lambda e: e["t"] == "info", 2)

    def encoder(self):
        return self.ask("EJ", lambda e: e["t"] == "enc", 1)
