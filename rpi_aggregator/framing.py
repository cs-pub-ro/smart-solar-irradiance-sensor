"""
    Implements a byte-stuffing framing protocol.
"""

# pylint: disable=I0011,C0103

import io

from driver import SerialDriver


ENDIANNESS = "<"  # little endian
FRAME_DELIMITER = 0x7E  # frame start / end delimiter byte
FRAME_DELIMITER_ESC = 0x5E  # escaped frame delimiter
FRAME_ESCAPE = 0x7D  # stuffed byte
FRAME_ESCAPE_ESC = 0x5D  # escaped stuffed byte

FRAME_STATE_WAITING = 0
FRAME_STATE_CAPTURING = 1
FRAME_STATE_ESCAPED = 10


class FramingProtocol:
    """
        Implements a byte stuffing serial framing protocol used for communicating with the
        slave devices.
    """
    def __init__(self, ser_driver: SerialDriver):
        self._ser_driver = ser_driver
    
    def write_frame(self, payload, flush=True):
        """
            Writes the specified frame to the serial line.
        """
        if flush:
            self.flush_input()
        # print('Sent: ' + ''.join(format(x, '02x') for x in payload))
        raw = bytearray()
        raw.append(FRAME_DELIMITER)
        raw += escape_data(payload)
        raw.append(FRAME_DELIMITER)
        self._ser_driver.write(raw)
    
    def read_frame(self, sync=False, timeout=None):
        """
            Reads and returns the raw data of a frame 
            (the contents between the start/end frame markers, decoded).
            
            You can optionally set a timeout for reading a byte.
            In this case, a TimeoutError is thrown.
            
            If the sync parameter is true, it will automatically read and discard everything until
            the first frame marker byte is found. 
            Otherwise, it will return None if the frame marker is not found immediately.
            
            If the packet is invalid / corrupted, will raise an exception.
        """
        data = bytearray()
        state = FRAME_STATE_WAITING
        while True:
            b_arr = self._ser_driver.read(1, timeout=timeout)
            if len(b_arr) < 1:
                error = TimeoutError("Timeout expired; received: %d" % (len(data),))
                error.received_data = data
                raise error
            b = b_arr[0]
            # print(b)
            if state == FRAME_STATE_WAITING:
                if b == FRAME_DELIMITER:
                    state = FRAME_STATE_CAPTURING
                elif not sync:
                    return None
            elif state == FRAME_STATE_CAPTURING:
                if b == FRAME_DELIMITER:
                    # at frame's end? check!
                    if data:
                        # we have a complete frame!
                        # print('Recv: ' + ''.join(format(x, '02x') for x in data))
                        return data
                    # else: discard the frame aka do nothing
                elif b == FRAME_ESCAPE:
                    # wait for the next byte, then unescape it
                    state = FRAME_STATE_ESCAPED
                else:
                    # append the byte to the frame payload buffer
                    data.append(b)
            elif state == FRAME_STATE_ESCAPED:
                if b == FRAME_DELIMITER_ESC:
                    data.append(FRAME_DELIMITER)
                    state = FRAME_STATE_CAPTURING
                elif b == FRAME_ESCAPE_ESC:
                    data.append(FRAME_ESCAPE)
                    state = FRAME_STATE_CAPTURING
    
    def flush_input(self):
        """ Clears the input buffer. """
        self._ser_driver.flush_input()


# Utility functions

def escape_data(data):
    """
        Escapes the given bytes using the protocol's byte stuffing specification.
    """
    esc_data = bytearray()
    for b in data:
        if b == FRAME_DELIMITER:
            esc_data.extend([FRAME_ESCAPE, FRAME_DELIMITER_ESC])
        elif b == FRAME_ESCAPE:
            esc_data.extend([FRAME_ESCAPE, FRAME_ESCAPE_ESC])
        else:
            esc_data.append(b)
    return esc_data


def unescape_data(esc_data):
    """
        The reverse of the escaping function above: removes stuffed bytes and returns 
        the data to its original form.
        
        Will throw an  if an invalid byte sequence is encountered (i.e. the frame may have errors).
    """
    data = bytearray()
    bs = io.BytesIO(esc_data)
    i = 0
    while True:
        b = bs.read(1)
        if len(b) < 1:
            break
        b = b[0]
        i += 1
        if b == FRAME_ESCAPE:
            b2 = bs.read(1)
            if len(b2) < 1:
                raise UnescapeDataException("Empty escape sequence!", i)
            b2 = b2[0]
            i += 1
            if b2 == FRAME_DELIMITER_ESC:
                data.append(FRAME_DELIMITER)
            elif b2 == FRAME_ESCAPE_ESC:
                data.append(FRAME_ESCAPE)
            else:
                raise UnescapeDataException("Invalid escaped byte: " % b2, i-1)
        else:
            data.append(b)
        
    return data


class UnescapeDataException(Exception):
    """
        Exception raised for invalid byte stuffing / escape sequences.
    """
    def __init__(self, message, offset):
        super().__init__(message)
        self.offset = offset

