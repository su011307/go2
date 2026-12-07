"""Small, bounded binary protocol used only inside an authenticated SSH stream."""
import json
import struct
import zlib

MAX_FRAME = 32 * 1024 * 1024


def encode(meta, payload=b''):
    header = json.dumps(meta, allow_nan=False, separators=(',', ':')).encode()
    body = zlib.compress(struct.pack('!I', len(header)) + header + payload, 1)
    if len(body) > MAX_FRAME:
        raise ValueError('visualization frame too large')
    return struct.pack('!I', len(body)) + body


def read_exact(stream, size):
    chunks = bytearray()
    while len(chunks) < size:
        part = stream.read(size - len(chunks))
        if not part:
            raise EOFError('SSH stream ended')
        chunks.extend(part)
    return bytes(chunks)


def receive(stream):
    size, = struct.unpack('!I', read_exact(stream, 4))
    if not 0 < size <= MAX_FRAME:
        raise ValueError('invalid visualization frame length')
    decoder = zlib.decompressobj()
    raw = decoder.decompress(read_exact(stream, size), MAX_FRAME + 1)
    if len(raw) > MAX_FRAME or not decoder.eof or decoder.unused_data:
        raise ValueError('invalid compressed visualization frame')
    if len(raw) < 4:
        raise ValueError('missing visualization header')
    header_size, = struct.unpack('!I', raw[:4])
    if not 0 < header_size <= min(len(raw)-4, 65536):
        raise ValueError('invalid visualization metadata')
    meta = json.loads(raw[4:4+header_size])
    if meta.get('protocol') != 1:
        raise ValueError('unsupported visualization protocol')
    return meta, raw[4+header_size:]
