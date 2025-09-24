"""
    Implements the serial driver.
"""

import fcntl
import termios
import serial


class SerialDriver():
    """ Abstracts serial communication. """
    
    def __init__(self, port=None, **options):
        self._port = port
        self._baud_rate = options.pop("baud_rate", 38400)
        self._options = options

        self._ser = None

    @property
    def port(self):
        """ Serial port. """
        if self._ser:
            return self._ser.port
        return self._port

    @port.setter
    def port(self, value):
        """ Changes the serial port. """
        self._port = value
        if self._ser:
            self._ser.port = value

    @property
    def baud_rate(self):
        """ Serial connection baud rate. """
        if self._ser:
            return self._ser.baudrate
        return self._baud_rate

    @baud_rate.setter
    def baud_rate(self, value):
        """ Changes the connection baud rate. """
        self._baud_rate = value
        if self._ser:
            self._ser.baudrate = value

    def open(self):
        """ (Re)Opens the serial device. """
        if self._ser:
            self.close()
        try:
            if self._options.get("disable_dtr", False):
                f = open(self._port)
                attrs = termios.tcgetattr(f)
                attrs[2] = attrs[2] & ~termios.HUPCL
                termios.tcsetattr(f, termios.TCSAFLUSH, attrs)
                f.close()

            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baud_rate,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=None, dsrdtr=False)

        except (IOError, termios.error) as e:
            self.close()
            raise SerialIOError(str(e)) from e
        
        # try to obtain exclusive lock on the port
        try:
            fcntl.flock(self._ser.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except IOError as e:
            self.close()
            raise SerialIOError(str(e)) from e

    def close(self):
        """ Closes the serial device. """
        try:
            if self._ser:
                self._ser.close()
        except (IOError, termios.error) as e:
            raise SerialIOError(str(e)) from e
        finally:
            self._ser = None

    def is_open(self):
        """ Tells whether the serial device is currently open. """
        return self._ser is not None

    def write(self, data):
        """ Sends the data to the serial device and returns the number of bytes sent. """
        self._check_device()
        try:
            return self._ser.write(data)
        except (IOError, termios.error) as e:
            raise SerialIOError("Failed to write data to the serial device") from e

    def read(self, size=1, timeout=None):
        """ Reads the specified number of bytes from the serial. May return
        less if timeout is reached. """
        self._ser.timeout = timeout
        try:
            return self._ser.read(size)
        except (IOError, termios.error) as e:
            raise SerialIOError("Failed to write data to the serial device") from e

    def flush_input(self):
        """ Flushes the input buffer. """
        self._check_device()
        try:
            self._ser.flush()
        except (IOError, termios.error) as e:
            raise SerialIOError("Failed to flush the buffers") from e

    def _check_device(self):
        if not self._ser:
            raise SerialIOError("The serial device is not open!")


class SerialIOError(IOError):
    """ Common class for serial I/O errors. """
    pass

