"""打开 COM3 静读指定秒数并打印。用法: python _capture.py [秒数]"""

import sys
import time

import serial

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0

s = serial.Serial("COM3", 115200, timeout=0.2)
end = time.time() + seconds
chunks = []
while time.time() < end:
    chunks.append(s.read(8192))
s.close()

data = b"".join(chunks)
text = data.decode("utf-8", "replace").encode("ascii", "replace").decode("ascii")
print("[bytes=%d]" % len(data))
print(text)
print("[END]")
