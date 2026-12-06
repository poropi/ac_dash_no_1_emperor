# 出典: ~/Documents/develop/ac_swift_zc32s/tools/acd.py（バスには無い）
#!/usr/bin/env python3
"""Assetto Corsa data.acd 展開/再パック。鍵生成は AcTools.AcdEncryption.dll(CreateKey) の IL から移植。
使い方:
  acd.py key <folder_name>
  acd.py unpack <data.acd> <out_dir> [--name FOLDER] [--order-file order.txt]
  acd.py pack <data_dir> <out.acd> --name FOLDER [--order order.txt]
鍵のフォルダ名は --name 省略時 acd の親フォルダ名。
"""
import os, struct, sys

def w32(x):
    x &= 0xffffffff
    return x - (1 << 32) if x >> 31 else x

def cdiv(a, b):  # C# 整数除算(0方向切り捨て)
    q = abs(a) // abs(b)
    return w32(q if (a < 0) == (b < 0) else -q)

def crem(a, b):
    r = abs(a) % abs(b)
    return -r if a < 0 else r

def i2b(x):  # IntToByte
    return (crem(x, 256) + 256) % 256

def create_key(name):
    s = [ord(c) for c in name.lower()]
    n = len(s)
    k0 = i2b(sum(s))
    b = 0
    for i in range(0, n - 1, 2):
        b = w32(b * s[i] - s[i + 1])
    k1 = i2b(b)
    c = 0
    for i in range(1, n - 3, 3):
        c = w32(c * s[i])
        c = cdiv(c, s[i + 1] + 27)
        c = w32(c + (-27 - s[i - 1]))
    k2 = i2b(c)
    d = 5763
    for i in range(1, n):
        d = w32(d - s[i])
    k3 = i2b(d)
    e = 66
    for i in range(1, n - 4, 4):
        e = w32((s[i] + 15) * e * (s[i - 1] + 15) + 22)
    k4 = i2b(e)
    f = 101
    for i in range(0, n - 2, 2):
        f = w32(f - s[i])
    k5 = i2b(f)
    g = 171
    for i in range(0, n - 2, 2):
        g = crem(g, s[i])
    k6 = i2b(g)
    h = 171
    for i in range(0, n - 1):
        h = w32(cdiv(h, s[i]) + s[i + 1])
    k7 = i2b(h)
    return "-".join(str(x) for x in (k0, k1, k2, k3, k4, k5, k6, k7))

def decrypt(data, key):
    k = key.encode(); L = len(k)
    return bytes((data[i] - k[i % L]) % 256 for i in range(len(data)))

def encrypt(data, key):
    k = key.encode(); L = len(k)
    return bytes((data[i] + k[i % L]) % 256 for i in range(len(data)))

def read_acd(path, name):
    b = open(path, 'rb').read(); key = create_key(name); p = 0
    if struct.unpack_from('<i', b, 0)[0] == -1111: p = 8
    out = []
    while p < len(b):
        n = struct.unpack_from('<i', b, p)[0]; p += 4
        nm = b[p:p + n].decode('ascii'); p += n
        l = struct.unpack_from('<i', b, p)[0]; p += 4
        raw = bytes(b[p + 4 * i] for i in range(l)); p += 4 * l
        out.append((nm, decrypt(raw, key)))
    return out

def write_acd(entries, path, name):
    key = create_key(name)
    with open(path, 'wb') as f:
        for nm, d in entries:
            f.write(struct.pack('<i', len(nm)) + nm.encode('ascii') + struct.pack('<i', len(d)))
            f.write(b''.join(bytes([x, 0, 0, 0]) for x in encrypt(d, key)))

def opt(a, f, default=None):
    return a[a.index(f) + 1] if f in a else default

if __name__ == '__main__':
    a = sys.argv[1:]
    if a[0] == 'key':
        print(create_key(a[1]))
    elif a[0] == 'unpack':
        src, out = a[1], a[2]
        name = opt(a, '--name') or os.path.basename(os.path.dirname(os.path.abspath(src)))
        os.makedirs(out, exist_ok=True)
        ents = read_acd(src, name)
        for nm, d in ents:
            open(os.path.join(out, nm), 'wb').write(d)
        of = opt(a, '--order-file')
        if of: open(of, 'w').write("\n".join(n for n, _ in ents) + "\n")
        print('key', create_key(name), 'entries', len(ents))
    elif a[0] == 'pack':
        d, out, name = a[1], a[2], opt(a, '--name')
        of = opt(a, '--order')
        names = [l.strip() for l in open(of) if l.strip()] if of else sorted(os.listdir(d))
        for f in os.listdir(d):
            if f not in names and not f.startswith('.'): names.append(f)
        write_acd([(n, open(os.path.join(d, n), 'rb').read()) for n in names], out, name)
        print('packed', len(names), 'key', create_key(name))
