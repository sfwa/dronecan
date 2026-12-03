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
import sys
import termios

_BAUD = {n: getattr(termios, 'B%d' % n) for n in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000,
                                                  921600, 1000000, 1500000, 2000000, 3000000)
         if hasattr(termios, 'B%d' % n)}


IOSSIOSPEED = 0x80045402      # macOS <IOKit/serial/ioss.h>: set any line speed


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
        except termios.error:
            attrs = None                               # not a terminal (a socket in tests): no line settings
        if attrs is not None:
            try:
                self._configure(attrs, int(baudrate))
            except Exception:
                os.close(self._fd)
                raise
        fcntl.fcntl(self._fd, fcntl.F_SETFL, fcntl.fcntl(self._fd, fcntl.F_GETFL) & ~os.O_NONBLOCK)

    def _configure(self, attrs, baud):
        """Raw 8N1 at `baud`: a termios rate constant, or on macOS any rate through IOSSIOSPEED
        (as pyserial does); an unsupported rate is an error, never the port's previous speed."""
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR |
                   termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF | termios.IXANY)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        if hasattr(termios, 'CRTSCTS'):
            cflag &= ~termios.CRTSCTS
        speed = _BAUD.get(baud)
        custom = speed is None
        if custom and sys.platform != 'darwin':
            raise SerialException('%s: baud rate %d has no termios constant on this platform '
                                  '(install pyserial for custom rates)' % (self.port, baud))
        if custom:
            speed = ispeed                             # placeholder; IOSSIOSPEED sets the real rate below
        cc = list(cc)
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        termios.tcsetattr(self._fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc])
        if custom:
            try:
                fcntl.ioctl(self._fd, IOSSIOSPEED, struct.pack('L', baud))
            except OSError as ex:
                raise SerialException('%s: cannot set baud rate %d: %s' % (self.port, baud, ex))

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
                if out:
                    break
                # Readable yet no data: the device went away (end of file). Raise as pyserial does,
                # so a reopening caller reopens instead of reading nothing in a tight loop.
                raise SerialException('%s reports readiness to read but returned no data '
                                      '(device disconnected?)' % (self.port,))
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
