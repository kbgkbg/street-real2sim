#!/usr/bin/env python3
"""Livox Mid-360 pcapng 분석: 포트별 패킷 크기/주기/대역폭, 제어 명령 시퀀스."""
import struct
import sys
from collections import defaultdict

LIDAR_IP = '192.168.1.142'
PORT_NAMES = {56000: 'discovery', 56100: 'cmd', 56101: 'cmd', 56200: 'push', 56201: 'push',
              56300: 'point', 56301: 'point', 56400: 'imu', 56401: 'imu', 56500: 'log', 56501: 'log'}
CMD_NAMES = {0x0000: 'discovery', 0x0100: 'set_param', 0x0101: 'query_param', 0x0102: 'push_msg',
             0x0200: 'reboot', 0x0201: 'reset', 0x0202: 'set_pps_sync', 0x0300: 'log_cfg',
             0x0301: 'log_collect', 0x0302: 'log_time_sync', 0x0303: 'log_debug_point_cloud'}
KEY_NAMES = {0x0000: 'pcl_data_type', 0x0001: 'pattern_mode', 0x0004: 'lidar_ipcfg',
             0x0005: 'state_info_host_ipcfg', 0x0006: 'point_data_host_ipcfg', 0x0007: 'imu_data_host_ipcfg',
             0x0012: 'install_attitude', 0x001A: 'work_tgt_mode', 0x001C: 'imu_data_en'}


def read_pcapng(path):
    """(ts_sec, frame_bytes) 를 순서대로 돌려준다. 링크 타입은 이더넷 가정."""
    with open(path, 'rb') as f:
        data = f.read()
    off, ts_res = 0, 1e-6
    while off + 12 <= len(data):
        btype, blen = struct.unpack_from('<II', data, off)
        if btype == 0x00000001 and blen > 20:  # IDB: if_tsresol 옵션 확인
            opt = off + 16
            while opt + 4 <= off + blen - 4:
                code, olen = struct.unpack_from('<HH', data, opt)
                if code == 0:
                    break
                if code == 9:
                    v = data[opt + 4]
                    ts_res = 2 ** -(v & 0x7f) if v & 0x80 else 10 ** -v
                opt += 4 + ((olen + 3) & ~3)
        elif btype == 0x00000006:  # EPB
            _, ts_hi, ts_lo, cap_len, _ = struct.unpack_from('<IIIII', data, off + 8)
            yield ((ts_hi << 32) | ts_lo) * ts_res, data[off + 28: off + 28 + cap_len]
        off += blen


def parse_udp(frame):
    if len(frame) < 42 or struct.unpack_from('!H', frame, 12)[0] != 0x0800:
        return None
    ihl = (frame[14] & 0x0f) * 4
    if frame[23] != 17:
        return None
    src = '.'.join(map(str, frame[26:30]))
    dst = '.'.join(map(str, frame[30:34]))
    flags_frag = struct.unpack_from('!H', frame, 20)[0]
    u = 14 + ihl
    sport, dport, ulen = struct.unpack_from('!HHH', frame, u)
    return src, dst, sport, dport, frame[u + 8: u + ulen], flags_frag


def describe_cmd(p):
    if len(p) < 24 or p[0] != 0xAA:
        return f'non-livox {len(p)}B'
    seq, cmd_id, cmd_type = struct.unpack_from('<IHB', p, 4)
    body = p[24:]
    name = CMD_NAMES.get(cmd_id, f'0x{cmd_id:04x}')
    kind = 'ACK' if cmd_type == 1 else 'REQ'
    extra = ''
    if cmd_id == 0x0100 and kind == 'REQ' and len(body) >= 4:
        n = struct.unpack_from('<H', body, 0)[0]
        o, items = 4, []
        for _ in range(n):
            k, l = struct.unpack_from('<HH', body, o)
            items.append(f"{KEY_NAMES.get(k, hex(k))}={body[o + 4:o + 4 + l].hex()}")
            o += 4 + l
        extra = ' ' + ', '.join(items)
    elif kind == 'ACK' and body:
        extra = f' ret={body[0]}'
    return f'{kind} seq={seq} {name}{extra}'


def main(path):
    stats = defaultdict(lambda: {'n': 0, 'bytes': 0, 'min': 1 << 30, 'max': 0, 't0': None, 't1': None})
    data_types, frags, cmds = defaultdict(int), 0, []
    t_start = None
    for ts, fr in read_pcapng(path):
        r = parse_udp(fr)
        if not r:
            continue
        src, dst, sport, dport, payload, ff = r
        t_start = t_start if t_start is not None else ts
        if ff & 0x3fff:
            frags += 1
        lidar_side = sport if src == LIDAR_IP else dport
        direction = 'lidar->host' if src == LIDAR_IP else 'host->lidar'
        key = (direction, PORT_NAMES.get(lidar_side, str(lidar_side)))
        s = stats[key]
        s['n'] += 1
        s['bytes'] += len(payload)
        s['min'] = min(s['min'], len(payload))
        s['max'] = max(s['max'], len(payload))
        s['t0'] = ts if s['t0'] is None else s['t0']
        s['t1'] = ts
        if key[1] == 'point' and len(payload) > 10:
            data_types[payload[10]] += 1
        if key[1] in ('cmd', 'discovery'):
            cmds.append(f'{ts - t_start:8.3f}s {direction:12s} {sport}->{dport} {describe_cmd(payload)}')

    print(f'== {path}')
    print(f"{'방향':12s} {'종류':10s} {'패킷수':>8s} {'pps':>8s} {'평균B':>7s} {'최소':>6s} {'최대':>6s} {'Mbps':>7s}")
    for (d, name), s in sorted(stats.items()):
        dur = max(s['t1'] - s['t0'], 1e-9)
        pps = s['n'] / dur if s['n'] > 1 else 0
        mbps = s['bytes'] * 8 / dur / 1e6 if s['n'] > 1 else 0
        print(f"{d:12s} {name:10s} {s['n']:8d} {pps:8.1f} {s['bytes'] / s['n']:7.0f} {s['min']:6d} {s['max']:6d} {mbps:7.2f}")
    print(f'포인트 data_type 분포: {dict(data_types)}  (1=고정밀 14B/점, 2=저정밀 8B/점)')
    print(f'IP 조각 패킷 수: {frags}')
    print(f'\n제어 명령 시퀀스 ({len(cmds)}개):')
    for c in cmds:
        print('  ' + c)


if __name__ == '__main__':
    main(sys.argv[1])
