#!/usr/bin/env python3
"""가짜 라이다: 이더넷 어댑터 없이 아이패드 앱까지 포함한 전체 경로를 시험하기 위한 도구.

녹화한 pcap 을 진짜 라이다처럼 아이패드 앱에 보낸다 (아이패드의 56x01 포트로).
처음엔 IDLE 이라 상태 푸시만 보내고, 앱을 거쳐 드라이버의 work_tgt_mode=01 명령이 오면
포인트·IMU 를 보내기 시작한다. 명령에는 ACK 로 답한다.

경로: fake_lidar(PC) -> 아이패드 앱 -> Tailscale -> relay_daemon(PC) -> 드라이버(PC)
앱 설정: '아이패드 이더넷 IP' = --ipad-ip, '라이다 IP' = --bind-ip
"""
import argparse
import asyncio
import socket
import struct
import time

from fake_ipad import KEY_WORK_TGT_MODE, TS_OFF, load, parse_set_param
from livox_proto import CMD_ACK, CMD_REQ, LIDAR_PORTS, PORT_IDS, pack_cmd, unpack_cmd


class FakeLidar:
    def __init__(self, args, stream, acks, push):
        self.args, self.stream, self.acks, self.push = args, stream, acks, push
        self.socks = {}
        self.streaming = False
        self.sent = 0
        self.cmds = 0

    def open(self):
        for pid in (1, 2, 3, 4):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024 * 1024)
            s.bind((self.args.bind_ip, LIDAR_PORTS[pid]))
            s.setblocking(False)
            self.socks[pid] = s

    def to_ipad(self, pid, payload):
        self.socks[pid].sendto(payload, (self.args.ipad_ip, LIDAR_PORTS[pid] + 1))
        self.sent += 1

    async def cmd_loop(self):
        loop = asyncio.get_running_loop()
        sock = self.socks[1]
        while True:
            data, addr = await loop.sock_recvfrom(sock, 2048)
            c = unpack_cmd(data)
            if not c or c[2] != CMD_REQ:
                continue
            seq, cmd_id, _, body = c
            self.cmds += 1
            if cmd_id == 0x0100:
                mode = parse_set_param(body).get(KEY_WORK_TGT_MODE)
                if mode == b'\x01' and not self.streaming:
                    print('[lidar] work_tgt_mode=01 수신 -> 포인트·IMU 전송 시작', flush=True)
                    self.streaming = True
                elif mode == b'\x02':
                    print('[lidar] work_tgt_mode=02 수신 -> 정지', flush=True)
                    self.streaming = False
                ack = b'\x00\x00\x00'
            else:
                ack = self.acks.get(cmd_id, b'\x00')
            sock.sendto(pack_cmd(seq, cmd_id, CMD_ACK, 1, ack), addr)

    async def push_loop(self):
        while True:
            self.to_ipad(PORT_IDS[56200], self.push)
            await asyncio.sleep(1.0)

    async def stream_loop(self):
        period = self.stream[-1][0] + 0.0005
        loop_n = 0
        while True:
            while not self.streaming:
                await asyncio.sleep(0.05)
            start = time.monotonic()
            shift = int(loop_n * period * 1e9)
            for t, pid, payload in self.stream:
                if not self.streaming:
                    break
                wait = start + t - time.monotonic()
                if wait > 0.002:
                    await asyncio.sleep(wait)
                if shift:
                    ts = struct.unpack_from('<Q', payload, TS_OFF)[0] + shift
                    payload = payload[:TS_OFF] + struct.pack('<Q', ts) + payload[TS_OFF + 8:]
                try:
                    self.to_ipad(pid, payload)
                except BlockingIOError:
                    pass
            loop_n += 1

    async def report(self):
        while True:
            await asyncio.sleep(5)
            state = '전송 중' if self.streaming else 'IDLE'
            print(f'[lidar] {state} | 보냄 {self.sent} 패킷, 받은 명령 {self.cmds}', flush=True)


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcap')
    ap.add_argument('--ipad-ip', required=True, help='아이패드 주소 (Tailscale IP 또는 Wi-Fi IP)')
    ap.add_argument('--bind-ip', required=True, help='이 PC 에서 라이다 행세할 주소 (아이패드에서 보이는 주소)')
    ap.add_argument('--lidar-ip', default='192.168.1.142', help='pcap 속 실제 라이다 IP')
    args = ap.parse_args()

    stream, acks, _, push = load(args.pcap, args.lidar_ip)
    lidar = FakeLidar(args, stream, acks, push)
    lidar.open()
    print(f'[lidar] {args.bind_ip}:56x00 -> 아이패드 {args.ipad_ip}:56x01, 녹화 {stream[-1][0]:.1f}초 반복', flush=True)
    await asyncio.gather(lidar.cmd_loop(), lidar.push_loop(), lidar.stream_loop(), lidar.report())


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
