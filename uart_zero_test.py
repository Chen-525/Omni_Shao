"""Bench only: 100 fixed zero frames, no movement commands. No port = offline check."""
import sys
import time

data = b'\xa5' + bytes(12)
crc = 0xffff
for b in data:
    crc ^= b
    for _ in range(8):
        crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
frame = data + crc.to_bytes(2, 'little')
print(frame.hex(' '))
if __name__ == '__main__' and len(sys.argv) == 3 and sys.argv[1] == '--port':
    import serial
    with serial.Serial(sys.argv[2], 115200, write_timeout=1, exclusive=True) as port:
        for _ in range(100):
            if port.write(frame) != 15:
                raise IOError('short write')
            time.sleep(0.02)
        port.flush()
    print('100 frames written; check uart2_diag in Keil.')
