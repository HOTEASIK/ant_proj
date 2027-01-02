"""기록 중인 mcap에 토픽별로 메시지가 몇 개 들어왔는지 센다. 아직 닫히지 않은 파일도 읽는다.

  /usr/bin/python3 mcap_peek.py <기록 폴더>
구독했다고 나와도 실제로는 하나도 안 들어올 수 있어서 만들었다 (2027-01-02, odom 0개).
"""
import collections
import ctypes
import glob
import os
import struct
import sys

# mcap 파일은 [종류 1바이트][길이 8바이트][내용]이 이어진다. 그중 세 종류만 본다.
# CHANNEL: 번호와 토픽 이름, MESSAGE: 메시지 하나, CHUNK: 위 둘을 묶어 압축한 덩어리
CHANNEL, MESSAGE, CHUNK = 4, 5, 6
# 시스템에 깔린 zstd 라이브러리를 바로 부른다. 파이썬 패키지를 따로 설치하지 않으려는 것이다
ZSTD = ctypes.CDLL('libzstd.so.1')
ZSTD.ZSTD_decompress.restype = ctypes.c_size_t
ZSTD.ZSTD_decompress.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t]


def records(data, at=0):
    """(종류, 내용). 끝이 덜 쓰였으면 거기서 그만둔다"""
    while at + 9 <= len(data):
        kind, size = data[at], struct.unpack_from('<Q', data, at + 1)[0]
        # 기록 중이라 마지막 것이 덜 쓰였을 수 있다
        if at + 9 + size > len(data):
            return
        yield kind, data[at + 9:at + 9 + size]
        at += 9 + size


# CHUNK의 압축을 푼다. 앞부분: 시작 시각 8, 끝 시각 8, 풀었을 때 크기 8, 검사값 4, 압축 이름 길이 4바이트
def unpack(chunk):
    size, _, length = struct.unpack_from('<QII', chunk, 16)
    packed = chunk[32 + length + 8:]
    # 압축하지 않은 덩어리
    if chunk[32:32 + length] != b'zstd':
        return packed
    out = ctypes.create_string_buffer(size)
    # 크기가 다르면 깨진 것이다. 빈 값을 돌려 개수에 넣지 않는다
    return out.raw if ZSTD.ZSTD_decompress(out, size, packed, len(packed)) == size else b''


def counts(folder):
    """{토픽: 개수}"""
    names, found = {}, collections.Counter()
    for path in sorted(glob.glob(os.path.join(folder, '*.mcap'))):
        with open(path, 'rb') as page:
            data = page.read()
        # 파일 맨 앞 8바이트는 mcap 표시라 건너뛴다
        for kind, body in records(data, 8):
            # 덩어리면 풀어서 그 안을, 아니면 그것 하나를 본다
            for inner, content in (records(unpack(body)) if kind == CHUNK else [(kind, body)]):
                if inner == CHANNEL:
                    number, _, length = struct.unpack_from('<HHI', content)
                    names[number] = content[8:8 + length].decode()
                elif inner == MESSAGE:
                    found[struct.unpack_from('<H', content)[0]] += 1
    # 번호를 토픽 이름으로 바꾼다
    return {names[number]: count for number, count in found.items() if number in names}


if __name__ == '__main__':
    for topic, count in sorted(counts(sys.argv[1]).items()):
        print(f'{count:7} {topic}')
