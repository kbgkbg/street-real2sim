#!/usr/bin/env python3
"""아이패드 + 라이다 흉내: 녹화한 pcap 을 터널 프레임으로 데몬에 재생한다 (Phase 1 테스트용).

- 실제 아이패드 앱처럼 탐색은 하지 않는다 (데몬이 저장된 응답으로 대신 답한다).
- 라이다처럼 동작한다: 처음엔 IDLE 이라 탐색 응답·상태 푸시만 보내고, 드라이버의
  work_tgt_mode=01 명령을 받으면 포인트·IMU 를 보내기 시작한다.
- 드라이버 명령에는 녹화본을 바탕으로 ACK 를 만들어 돌려준다 (seq, CRC 다시 계산).
- 포인트·IMU 타임스탬프는 반복할 때마다 이어지도록 고쳐 쓴다.
"""
import argparse
import asyncio
import os
import random
import socket
import struct

import numpy as np
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
from analyze_pcap import parse_udp, read_pcapng  # noqa: E402
from livox_proto import (ALT, FRAME_ALT, CMD_ACK, CMD_REQ, FRAME_HELLO, PORT_IDS, pack_cmd, pack_frame,  # noqa: E402
                         unpack_cmd, unpack_frame)

KEY_WORK_TGT_MODE = 0x001A
TS_OFF = 28  # 포인트/IMU 패킷 헤더의 timestamp(u64, ns) 위치


def load(path, lidar_ip):
    stream, acks, discovery, push = [], {}, None, None
    for ts, fr in read_pcapng(path):
        r = parse_udp(fr)
        if not r or r[0] != lidar_ip:
            continue
        _, _, sport, _, payload, _ = r
        if sport == 56000 and discovery is None:
            discovery = payload
        elif sport == 56100:
            c = unpack_cmd(payload)
            if c and c[2] == CMD_ACK:
                acks.setdefault(c[1], c[3])
        elif sport == 56200 and push is None:
            push = payload
        elif sport in (56300, 56400):
            stream.append((ts, PORT_IDS[sport], payload))
    # 녹화 도중 데이터 형식이 바뀌었으면 마지막 형식 구간만 쓴다
    point_types = [p[10] for _, pid, p in stream if pid == PORT_IDS[56300]]
    last_type = point_types[-1]
    first = next(i for i, (_, pid, p) in enumerate(stream) if pid == PORT_IDS[56300] and p[10] == last_type)
    stream = stream[first:]
    t0 = stream[0][0]
    return [(ts - t0, pid, p) for ts, pid, p in stream], acks, discovery, push


def parse_set_param(data):
    n = struct.unpack_from('<H', data, 0)[0]
    o, kv = 4, {}
    for _ in range(n):
        k, l = struct.unpack_from('<HH', data, o)
        kv[k] = data[o + 4:o + 4 + l]
        o += 4 + l
    return kv


class FakeIpad(asyncio.DatagramProtocol):
    def __init__(self, args, stream, acks, discovery, push):
        self.args, self.stream, self.acks = args, stream, acks
        self.discovery, self.push = discovery, push
        self.seq = 0
        self.streaming = False
        self.sent = 0
        self.lost = 0
        self.cmds = 0
        self.transport = None

    def send(self, pid, payload, dup=False):
        self.seq += 1
        frame = pack_frame(pid, self.seq, payload)
        copies = 2 if dup else 1
        for _ in range(copies):
            if random.random() < self.args.loss:
                self.lost += 1
                continue
            self.transport.sendto(frame, self.daemon)
        self.sent += 1

    def connection_made(self, transport):
        self.transport = transport
        self.daemon = (self.args.daemon_ip, self.args.daemon_port)

    def datagram_received(self, data, addr):
        f = unpack_frame(data)
        if not f or f[0] != PORT_IDS[56100]:
            return
        c = unpack_cmd(f[2])
        if not c or c[2] != CMD_REQ:
            return
        seq, cmd_id, _, body = c
        self.cmds += 1
        if cmd_id == 0x0100:
            kv = parse_set_param(body)
            if kv.get(KEY_WORK_TGT_MODE) == b'\x01' and not self.streaming:
                print('[fake] work_tgt_mode=01 수신 -> 포인트·IMU 전송 시작', flush=True)
                self.streaming = True
            elif kv.get(KEY_WORK_TGT_MODE) == b'\x02':
                print('[fake] work_tgt_mode=02 수신 -> 정지', flush=True)
                self.streaming = False
            ack_data = b'\x00\x00\x00'  # ret_code 0, error_key 0
        else:
            ack_data = self.acks.get(cmd_id, b'\x00')
        self.send(PORT_IDS[56100], pack_cmd(seq, cmd_id, CMD_ACK, 1, ack_data))

    async def slow_loop(self):
        while True:
            self.transport.sendto(pack_frame(FRAME_HELLO, 0), self.daemon)
            self.send(PORT_IDS[56200], self.push)
            if self.args.alt:   # 기압계 흉내: 천천히 오르내리는 상대 고도, 두 번씩
                up = time.monotonic()
                frame = pack_frame(FRAME_ALT, 0, ALT.pack(up, 0.5 * np.sin(up / 20), 101.3))
                for _ in range(2):
                    self.transport.sendto(frame, self.daemon)
            await asyncio.sleep(1.0)

    async def stream_loop(self):
        period = self.stream[-1][0] + 0.0005
        loop_n = 0
        while True:
            while not self.streaming:
                await asyncio.sleep(0.05)
            start = time.monotonic()
            ts_shift = int(loop_n * period * 1e9)
            stall, stall_until = 0.0, 0.0
            for t, pid, payload in self.stream:
                if not self.streaming:
                    break
                if self.args.jitter and t >= stall_until:
                    # 셀룰러 흉내: 0.1초마다 지연을 새로 뽑는다 (순서는 유지되므로 몰려서 도착한다)
                    stall = random.choice([0.0, 0.01, 0.03, 0.05, 0.1, self.args.jitter])
                    stall_until = t + 0.1
                wait = start + t + stall - time.monotonic()
                if wait > 0.002:
                    await asyncio.sleep(wait)
                if ts_shift:
                    ts = struct.unpack_from('<Q', payload, TS_OFF)[0] + ts_shift
                    payload = payload[:TS_OFF] + struct.pack('<Q', ts) + payload[TS_OFF + 8:]
                self.send(pid, payload, dup=(pid == PORT_IDS[56400] and self.args.dup_imu))
            loop_n += 1

    async def report(self):
        while True:
            await asyncio.sleep(5)
            print(f'[fake] 보냄 {self.sent} 프레임, 일부러 버림 {self.lost}, 받은 명령 {self.cmds}', flush=True)


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcap')
    ap.add_argument('--daemon-ip', default='127.0.0.1')
    ap.add_argument('--daemon-port', type=int, default=57000)
    ap.add_argument('--lidar-ip', default='192.168.1.142')
    ap.add_argument('--loss', type=float, default=0.0, help='일부러 버릴 비율 (0~1)')
    ap.add_argument('--jitter', type=float, default=0.0, help='셀룰러처럼 최대 이만큼(초) 지연이 흔들리게')
    ap.add_argument('--alt', action='store_true', help='기압 고도 프레임도 보낸다')
    ap.add_argument('--dup-imu', action='store_true', help='IMU 프레임을 두 번 보낸다')
    args = ap.parse_args()

    stream, acks, discovery, push = load(args.pcap, args.lidar_ip)
    print(f'[fake] {args.pcap}: 포인트/IMU {len(stream)}개 ({stream[-1][0]:.1f}초), ACK 종류 {len(acks)}',
          flush=True)
    loop = asyncio.get_running_loop()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024 * 1024)
    sock.bind(('0.0.0.0', 0))
    _, proto = await loop.create_datagram_endpoint(
        lambda: FakeIpad(args, stream, acks, discovery, push), sock=sock)
    await asyncio.gather(proto.slow_loop(), proto.stream_loop(), proto.report())


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
