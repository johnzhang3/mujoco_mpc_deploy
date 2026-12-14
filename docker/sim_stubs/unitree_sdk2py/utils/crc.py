"""CRC stub: CRC-32 over the 12 leg motor commands."""
import struct
import zlib


class CRC:
    def Crc(self, msg):
        payload = b"".join(
            struct.pack("<5f", m.q, m.dq, m.kp, m.kd, m.tau) for m in msg.motor_cmd[:12]
        )
        return zlib.crc32(payload)
