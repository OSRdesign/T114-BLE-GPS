# PlatformIO post-build script: turns firmware.hex into firmware.uf2 for the
# Adafruit nRF52 bootloader on the T114 (double tap RST, copy the file to the drive).
import struct
Import("env")  # noqa: F821

FAMILY = 0xADA52840  # nRF52840
MAGIC0, MAGIC1, MAGIC2 = 0x0A324655, 0x9E5D5157, 0x0AB16F30
CHUNK = 256


def read_hex(path):
    mem = {}
    base = 0
    with open(path) as f:
        for ln in f:
            ln = ln.strip()
            if not ln.startswith(":"):
                continue
            raw = bytes.fromhex(ln[1:])
            n, addr, typ = raw[0], (raw[1] << 8) | raw[2], raw[3]
            data = raw[4:4 + n]
            if typ == 0:
                for i, b in enumerate(data):
                    mem[base + addr + i] = b
            elif typ == 2:
                base = ((data[0] << 8) | data[1]) << 4
            elif typ == 4:
                base = ((data[0] << 8) | data[1]) << 16
    return mem


def hex_to_uf2(source, target, env):
    hex_path = str(target[0])
    mem = read_hex(hex_path)
    if not mem:
        print("make_uf2: empty hex, skipped")
        return
    start = min(mem) & ~(CHUNK - 1)
    end = max(mem)
    blocks = []
    for a in range(start, end + 1, CHUNK):
        chunk = bytes(mem.get(a + i, 0xFF) for i in range(CHUNK))
        if chunk != b"\xff" * CHUNK:
            blocks.append((a, chunk))
    out = bytearray()
    for i, (a, chunk) in enumerate(blocks):
        hdr = struct.pack("<IIIIIIII", MAGIC0, MAGIC1, 0x2000, a, CHUNK, i, len(blocks), FAMILY)
        out += hdr + chunk + b"\x00" * (476 - CHUNK) + struct.pack("<I", MAGIC2)
    uf2 = hex_path.rsplit(".", 1)[0] + ".uf2"
    with open(uf2, "wb") as f:
        f.write(out)
    print("make_uf2: wrote %s (%d bytes, app starts at 0x%X)" % (uf2, len(out), start))


env.AddPostAction("$BUILD_DIR/${PROGNAME}.hex", hex_to_uf2)  # noqa: F821
