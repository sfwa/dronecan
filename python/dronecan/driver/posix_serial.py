#
# sfwa-dronecan: the part of pyserial's API the SLCAN driver uses, on POSIX termios, so SLCAN
# needs no third-party package on Linux and macOS (pyserial is still used when installed, and
# on Windows).  MIT licence.
#
import errno
import fcntl
import os
import select
import struct
import termios

_BAUD = {n: getattr(termios, 'B%d' % n) for n in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000,
                                                  921600, 1000000, 1500000, 2000000, 3000000)
         if hasattr(termios, 'B%d' % n)}


class SerialException(IOError):
    pass


class Serial(object):
    def __init__(self, port, baudrate=115200, timeout=None):
        self.port = port
        self.timeout = timeout
        try:
            self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as ex:
            raise SerialException('could not open %s: %s' % (port, ex))
        try:
            attrs = termios.tcgetattr(self._fd)
            iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
            iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR |
                       termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF | termios.IXANY)
            oflag &= ~termios.OPOST
            lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
            cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
            cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
            if hasattr(termios, 'CRTSCTS'):
                cflag &= ~termios.CRTSCTS
            speed = _BAUD.get(int(baudrate), ispeed)   # USB CDC adapters ignore the rate anyway
            cc = list(cc)
            cc[termios.VMIN] = 0
            cc[termios.VTIME] = 0
            termios.tcsetattr(self._fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc])
        except termios.error:
            pass                                       # not a tty (a pty or socket in tests): fine
        fcntl.fcntl(self._fd, fcntl.F_SETFL, fcntl.fcntl(self._fd, fcntl.F_GETFL) & ~os.O_NONBLOCK)

    def fileno(self):
        return self._fd

    def read(self, n=1):
        out = bytearray()
        while len(out) < n:
            r, _, _ = select.select([self._fd], [], [], self.timeout)
            if not r:
                break
            try:
                chunk = os.read(self._fd, n - len(out))
            except OSError as ex:
                if ex.errno in (errno.EAGAIN, errno.EINTR):
                    continue
                raise SerialException(str(ex))
            if not chunk:
                break
            out += chunk
            if self.timeout == 0:
                break
        return bytes(out)

    def write(self, data):
        data = bytes(data)
        total = 0
        while total < len(data):
            total += os.write(self._fd, data[total:])
        return total

    def flush(self):
        try:
            termios.tcdrain(self._fd)
        except termios.error:
            pass

    def inWaiting(self):
        try:
            buf = fcntl.ioctl(self._fd, termios.FIONREAD, struct.pack('I', 0))
            return struct.unpack('I', buf)[0]
        except OSError:
            return 0

    in_waiting = property(inWaiting)

    def flushInput(self):
        try:
            termios.tcflush(self._fd, termios.TCIFLUSH)
        except termios.error:
            pass

    reset_input_buffer = flushInput

    def close(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None
