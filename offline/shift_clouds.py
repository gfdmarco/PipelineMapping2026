import sys, struct
src, dst, off = sys.argv[1], sys.argv[2], float(sys.argv[3])
f, g = open(src, 'rb'), open(dst, 'wb')
while True:
    h = f.read(12)
    if not h: break
    t, n = struct.unpack('<di', h); b = f.read(12 * n)
    g.write(struct.pack('<di', t + off, n)); g.write(b)
