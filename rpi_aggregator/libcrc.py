
import numpy as np
import struct
import crcmod


def check_crc(*args):
    recv_crc = 0
    i = 0

    calc_crc = crcmod.crcmod.predefined.Crc('xmodem')

    try:
        data = bytes(args[0])

        if (data is not None):

            if (len(data) >= 3):
            
                calc_crc.update(data[:-2])

                calc_crc = calc_crc.crcValue

                recv_crc = data[len(data)-1] << 8 & 0xff00
                recv_crc = recv_crc | data[len(data)-2]

                if (recv_crc == calc_crc):
                    return True
                else:
                    return False
            else:
                return False

        else:
            return False    


    except Exception as e:
        print("CRC exception: %s" %str(e))
        return False

    