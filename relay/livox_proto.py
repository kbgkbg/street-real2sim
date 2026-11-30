"""Livox 중계 공용 정의: 터널 프레임과 Livox SDK2 제어 패킷."""
import struct
import zlib

# 터널 프레임: [port_id 1B][seq 4B BE][원본 페이로드]
FRAME_HDR = struct.Struct('!BI')
FRAME_HELLO = 0xFF  # 페이로드 없는 연결 알림 (아이패드 -> 데몬)
FRAME_ALT = 0xFE    # 아이패드 기압계: <ddd uptime 초, 상대 고도 m, 기압 kPa (아이패드 -> 데몬)
ALT = struct.Struct('<ddd')
FRAME_GPS = 0xFD    # 아이패드 GPS: <9d 벽시계, 위도, 경도, 고도(해수면), 고도(타원체), 수평/수직 정확도 m, 방향, 속도
GPS = struct.Struct('<9d')

# port_id -> 라이다 쪽 포트. 호스트 쪽 포트는 +1 (탐색 56000 만 예외로 같은 포트)
LIDAR_PORTS = {0: 56000, 1: 56100, 2: 56200, 3: 56300, 4: 56400, 5: 56500}
PORT_IDS = {p: i for i, p in LIDAR_PORTS.items()}
PORT_NAMES = {0: 'discovery', 1: 'cmd', 2: 'push', 3: 'point', 4: 'imu', 5: 'log', FRAME_ALT: 'alt', FRAME_GPS: 'gps', FRAME_HELLO: 'hello'}


def host_port(port_id):
    lp = LIDAR_PORTS[port_id]
    return lp if port_id == 0 else lp + 1


def pack_frame(port_id, seq, payload=b''):
    return FRAME_HDR.pack(port_id, seq & 0xFFFFFFFF) + payload


def unpack_frame(data):
    if len(data) < FRAME_HDR.size:
        return None
    port_id, seq = FRAME_HDR.unpack_from(data)
    return port_id, seq, data[FRAME_HDR.size:]


# Livox SDK2 제어 패킷: sof ver len seq cmd_id cmd_type sender rsvd[6] crc16 crc32 data
CMD_HDR = struct.Struct('<BBHIHBB6sHI')
CMD_REQ, CMD_ACK = 0, 1


def crc16_ccitt(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def pack_cmd(seq, cmd_id, cmd_type, sender_type, data=b''):
    length = CMD_HDR.size + len(data)
    head = struct.pack('<BBHIHBB6s', 0xAA, 0, length, seq, cmd_id, cmd_type, sender_type, b'\0' * 6)
    crc32 = zlib.crc32(data) if data else 0
    return head + struct.pack('<HI', crc16_ccitt(head), crc32) + data


def unpack_cmd(p):
    """(seq, cmd_id, cmd_type, data) 또는 None."""
    if len(p) < CMD_HDR.size or p[0] != 0xAA:
        return None
    _, _, _, seq, cmd_id, cmd_type, _, _, _, _ = CMD_HDR.unpack_from(p)
    return seq, cmd_id, cmd_type, p[CMD_HDR.size:]
