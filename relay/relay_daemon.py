#!/usr/bin/env python3
"""워크스테이션 중계 데몬: 터널로 받은 Livox 패킷을 로컬에 '가짜 라이다'로 재현한다.

- 터널(UDP, 기본 57000)로 아이패드에서 [port_id][seq][페이로드] 프레임을 받는다.
- LIDAR_IP:563xx 에 bind 한 소켓에서 HOST_IP:563xx+1 로 다시 쏜다. 출발지가 진짜 라이다와 같아서
  Livox ROS Driver2 는 차이를 모른다.
- 탐색: iOS 는 브로드캐스트 수신에 별도 권한이 필요해서, 아이패드가 연결돼 있는 동안 데몬이 저장된
  탐색 응답(discovery_reply.bin)을 1초마다 LIDAR_IP:56000 -> HOST_IP:56000 으로 대신 보낸다.
  아이패드가 port_id 0 프레임을 보내면 그 내용으로 갱신한다.
- 드라이버가 LIDAR_IP:56x00 으로 보낸 제어 명령은 프레임으로 감싸 아이패드로 돌려보낸다.
- 시각 보정: 라이다에 PTP 가 없으면 드라이버는 패킷 '도착 시각'을 타임스탬프로 쓴다. 셀룰러에선 이게
  수십~수백 ms 흔들려 FAST-LIO 를 망친다. 그래서 포인트·IMU 패킷의 라이다 내부 시각을 PC 시계로 환산해 넣고
  time_type 을 PTP 로 표시한다. 드라이버는 그 값을 그대로 쓴다 (--no-retime 으로 끔).
- 사전 준비: tools/relay_iface.sh up (livox0 에 LIDAR_IP, HOST_IP 부여)
"""
import argparse
import asyncio
import collections
import os
import socket
import struct
import time

from livox_proto import ALT, FRAME_ALT, FRAME_GPS, GPS, FRAME_HELLO, LIDAR_PORTS, PORT_NAMES, host_port, pack_frame, unpack_frame

PEER_TIMEOUT = 3.0
DEDUP_WINDOW = 8192
TIME_TYPE_OFF, TS_OFF, HEADER_LEN = 11, 28, 36  # LivoxLidarEthernetPacket
TIME_TYPE_NOSYNC, TIME_TYPE_PTP = 0, 1


class Retimer:
    """라이다 내부 시각(ns) -> PC 벽시계 ns.
    offset = (도착 시각 - 라이다 시각) 의 최솟값, 즉 가장 빨리 도착한 패킷 기준이라 망 지연 흔들림이 빠진다.
    처음 3초는 최솟값을 바로 따르고, 그 뒤엔 10초마다 최근 최솟값 쪽으로 최대 2 ms 씩만 옮겨
    두 시계의 미세한 속도 차이만 따라간다. 1초 넘게 어긋나면 라이다가 다시 켜진 것으로 보고 새로 잡는다.
    """
    WARMUP_NS, WINDOW_NS, SLEW_NS, RESET_NS = 3_000_000_000, 10_000_000_000, 2_000_000, 1_000_000_000

    def __init__(self):
        self.offset = None
        self.t0 = self.win_start = 0
        self.win_min = None
        self.resets = 0

    def apply(self, payload):
        if len(payload) < HEADER_LEN or payload[TIME_TYPE_OFF] != TIME_TYPE_NOSYNC:
            return payload
        lidar_ns = struct.unpack_from('<Q', payload, TS_OFF)[0]
        now = time.time_ns()
        d = now - lidar_ns
        if self.offset is None or abs(d - self.offset) > self.RESET_NS:
            if self.offset is not None:
                self.resets += 1
            self.offset, self.t0, self.win_start, self.win_min = d, now, now, d
        self.win_min = min(self.win_min, d)
        if now - self.t0 < self.WARMUP_NS:
            self.offset = min(self.offset, d)
        elif now - self.win_start >= self.WINDOW_NS:
            self.offset += max(-self.SLEW_NS, min(self.SLEW_NS, self.win_min - self.offset))
            self.win_start, self.win_min = now, d
        out = bytearray(payload)
        out[TIME_TYPE_OFF] = TIME_TYPE_PTP
        struct.pack_into('<Q', out, TS_OFF, lidar_ns + self.offset)
        return bytes(out)


class Stats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.rx = collections.Counter()
        self.rx_bytes = collections.Counter()
        self.tx = collections.Counter()
        self.dup = 0
        self.uniq = 0
        self.alt = 0
        self.gps = 0
        self.seq_lo = None
        self.seq_hi = None
        self.t0 = time.monotonic()


class Relay:
    def __init__(self, args):
        self.args = args
        self.peer = None
        self.peer_seen = 0.0
        self.out_seq = 0
        self.seen = set()
        self.seen_order = collections.deque()
        self.stats = Stats()
        self.lidar_transports = {}
        self.tunnel = None
        self.no_peer_drops = 0
        self.discovery = None
        self.retimer = None if args.no_retime else Retimer()
        self.alt_last, self.alt_file, self.alt_day = None, None, None
        self.gps_last, self.gps_file, self.gps_day = None, None, None
        if os.path.exists(args.discovery_file):
            with open(args.discovery_file, 'rb') as f:
                self.discovery = f.read()

    # 터널 -> 드라이버
    def on_tunnel(self, data, addr):
        f = unpack_frame(data)
        if f is None:
            return
        port_id, seq, payload = f
        if addr != self.peer:
            print(f'[relay] 아이패드 연결: {addr[0]}:{addr[1]}', flush=True)
        self.peer, self.peer_seen = addr, time.monotonic()
        if port_id == FRAME_HELLO:
            # 앱은 서버 프레임이 3초 동안 없으면 '서버 응답 없음'을 띄운다. 명령은 초기화 때만 오므로 hello 에 답해 준다
            self.tunnel.sendto(pack_frame(FRAME_HELLO, 0), addr)
            return
        if port_id == FRAME_ALT:
            self.on_altitude(payload)
            return
        if port_id == FRAME_GPS:
            self.on_gps(payload)
            return
        if port_id == 0:
            self.discovery = payload
            return
        if port_id not in self.lidar_transports:
            return
        st = self.stats
        if seq in self.seen:
            st.dup += 1
            return
        self.seen.add(seq)
        self.seen_order.append(seq)
        if len(self.seen_order) > DEDUP_WINDOW:
            self.seen.discard(self.seen_order.popleft())
        st.uniq += 1
        st.seq_lo = seq if st.seq_lo is None else min(st.seq_lo, seq)
        st.seq_hi = seq if st.seq_hi is None else max(st.seq_hi, seq)
        st.rx[port_id] += 1
        st.rx_bytes[port_id] += len(payload)
        if self.retimer and port_id in (3, 4):
            payload = self.retimer.apply(payload)
        self.lidar_transports[port_id].sendto(payload, (self.args.host_ip, host_port(port_id)))

    # 드라이버 -> 터널
    def on_altitude(self, payload):
        """기압 고도를 날짜별 CSV 로 남긴다 (gs/tools/loop_close.py 가 벽시계로 찾아 쓴다).
        wall: 받은 벽시계, uptime: 아이패드 시계 (중계를 다시 시작하면 상대 고도가 0 부터 다시 시작한다)."""
        if len(payload) < ALT.size:
            return
        uptime, alt, kpa = ALT.unpack_from(payload)
        if uptime == self.alt_last:
            return                                   # 두 번 보낸 것 중 두 번째
        self.alt_last = uptime
        self.stats.alt += 1
        day = time.strftime('%Y%m%d')
        if self.alt_file is None or self.alt_day != day:
            if self.alt_file:
                self.alt_file.close()
            os.makedirs(self.args.alt_dir, exist_ok=True)
            path = os.path.join(self.args.alt_dir, f'{day}.csv')
            new = not os.path.exists(path)
            self.alt_file, self.alt_day = open(path, 'a', buffering=1), day
            if new:
                self.alt_file.write('wall,uptime,rel_alt_m,pressure_kpa\n')
        self.alt_file.write(f'{time.time():.3f},{uptime:.3f},{alt:.3f},{kpa:.4f}\n')

    def on_gps(self, payload):
        """GPS 를 날짜별 CSV 로 (gs/tools/gps_align.py 가 GLIM 맵을 위도/경도와 북쪽에 맞출 때 쓴다)."""
        if len(payload) < GPS.size:
            return
        v = GPS.unpack_from(payload)
        if v[0] == self.gps_last:
            return                                   # 두 번 보낸 것 중 두 번째
        self.gps_last = v[0]
        self.stats.gps += 1
        day = time.strftime('%Y%m%d')
        if self.gps_file is None or self.gps_day != day:
            if self.gps_file:
                self.gps_file.close()
            os.makedirs(self.args.gps_dir, exist_ok=True)
            path = os.path.join(self.args.gps_dir, f'{day}.csv')
            new = not os.path.exists(path)
            self.gps_file, self.gps_day = open(path, 'a', buffering=1), day
            if new:
                self.gps_file.write('recv_wall,wall,lat,lon,alt_msl,alt_ellipsoid,h_acc,v_acc,course,speed\n')
        self.gps_file.write(f'{time.time():.3f},{v[0]:.3f},{v[1]:.9f},{v[2]:.9f},{v[3]:.3f},{v[4]:.3f},{v[5]:.2f},{v[6]:.2f},{v[7]:.2f},{v[8]:.3f}\n')

    def on_driver(self, port_id, data, addr):
        if not self.peer_alive():
            self.no_peer_drops += 1
            return
        self.out_seq += 1
        self.tunnel.sendto(pack_frame(port_id, self.out_seq, data), self.peer)
        self.stats.tx[port_id] += 1

    def peer_alive(self):
        return self.peer is not None and time.monotonic() - self.peer_seen <= PEER_TIMEOUT

    async def answer_discovery(self):
        while True:
            if self.discovery and self.peer_alive():
                self.lidar_transports[0].sendto(self.discovery, (self.args.host_ip, host_port(0)))
            await asyncio.sleep(1.0)

    async def report(self):
        while True:
            await asyncio.sleep(self.args.stats)
            st = self.stats
            dt = time.monotonic() - st.t0
            parts = []
            for pid in sorted(set(st.rx) | set(st.tx)):
                s = f'{PORT_NAMES[pid]} {st.rx[pid] / dt:.0f}pps'
                if st.rx_bytes[pid]:
                    s += f' {st.rx_bytes[pid] * 8 / dt / 1e6:.2f}Mbps'
                if st.tx[pid]:
                    s += f' 명령{st.tx[pid]}'
                parts.append(s)
            loss = ''
            if st.seq_hi is not None:
                expected = st.seq_hi - st.seq_lo + 1
                lost = max(expected - st.uniq, 0)
                loss = f' | 유실 {lost / expected * 100:.2f}% 중복 {st.dup}'
            state = '연결됨' if self.peer_alive() else '대기 중'
            alt = (f' | 기압 고도 {st.alt}개' if st.alt else '') + (f' | GPS {st.gps}개' if st.gps else '')
            drops = alt + f' | 미연결 드롭 {self.no_peer_drops}' if self.no_peer_drops else alt
            print(f'[relay] {state} | ' + (', '.join(parts) or '수신 없음') + loss + drops, flush=True)
            st.reset()


class _Proto(asyncio.DatagramProtocol):
    def __init__(self, cb):
        self.cb = cb

    def datagram_received(self, data, addr):
        self.cb(data, addr)


def make_socket(ip, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024 * 1024)
    s.bind((ip, port))
    return s


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tunnel-ip', default='0.0.0.0')
    ap.add_argument('--tunnel-port', type=int, default=57000)
    ap.add_argument('--gps-dir', default=os.path.expanduser('~/livox_ws/logs/gps'), help='GPS CSV 폴더')
    ap.add_argument('--alt-dir', default=os.path.expanduser('~/livox_ws/logs/altitude'), help='기압 고도 CSV 폴더')
    ap.add_argument('--lidar-ip', default='192.168.1.142')
    ap.add_argument('--host-ip', default='192.168.1.50')
    ap.add_argument('--discovery-file', default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                             'discovery_reply.bin'))
    ap.add_argument('--no-retime', action='store_true', help='시각 보정 끄기 (드라이버가 도착 시각을 씀)')
    ap.add_argument('--stats', type=float, default=5.0, help='통계 출력 주기(초)')
    args = ap.parse_args()

    loop = asyncio.get_running_loop()
    relay = Relay(args)
    relay.tunnel, _ = await loop.create_datagram_endpoint(
        lambda: _Proto(relay.on_tunnel), sock=make_socket(args.tunnel_ip, args.tunnel_port))
    for pid, port in LIDAR_PORTS.items():
        try:
            sock = make_socket(args.lidar_ip, port)
        except OSError as e:
            raise SystemExit(f'{args.lidar_ip}:{port} bind 실패 ({e}). tools/relay_iface.sh up 했는지 확인')
        tr, _ = await loop.create_datagram_endpoint(
            lambda pid=pid: _Proto(lambda d, a: relay.on_driver(pid, d, a)), sock=sock)
        relay.lidar_transports[pid] = tr
    print(f'[relay] 터널 {args.tunnel_ip}:{args.tunnel_port}, 가짜 라이다 {args.lidar_ip} -> 호스트 {args.host_ip}',
          flush=True)
    if relay.discovery is None:
        print(f'[relay] 경고: {args.discovery_file} 없음. 아이패드가 탐색 응답을 보내기 전엔 드라이버가 못 붙는다', flush=True)
    await asyncio.gather(relay.report(), relay.answer_discovery())


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
