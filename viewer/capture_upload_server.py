#!/usr/bin/env python3
"""아이패드 촬영 세션 받는 서버 (앱 '촬영' 탭의 '올리기').

PUT  /upload/<세션>/<상대경로>   파일 저장 -> ~/livox_ws/captures_ipad/<세션>/<상대경로>
HEAD /upload/<세션>/<상대경로>   있으면 200 + Content-Length (앱이 이어 올리기에 씀), 없으면 404
"""
import argparse
import os
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

ROOT = os.path.expanduser('~/livox_ws/captures_ipad')
SAFE = re.compile(r'^[A-Za-z0-9_.-]+$')


def resolve(path):
    parts = unquote(urlparse(path).path).strip('/').split('/')
    if len(parts) < 3 or parts[0] != 'upload' or not all(SAFE.match(p) and p not in ('.', '..') for p in parts[1:]):
        return None
    return os.path.join(ROOT, *parts[1:])


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def reply(self, code, length=0):
        self.send_response(code)
        self.send_header('Content-Length', str(length))
        self.end_headers()

    def do_HEAD(self):
        dst = resolve(self.path)
        if dst and os.path.isfile(dst):
            self.reply(200, os.path.getsize(dst))
        else:
            self.reply(404)

    def do_PUT(self):
        dst = resolve(self.path)
        n = int(self.headers.get('Content-Length', 0))
        if not dst:
            self.reply(400)
            return
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        tmp = dst + '.part'
        with open(tmp, 'wb') as f:
            left = n
            while left > 0:
                chunk = self.rfile.read(min(left, 1 << 20))
                if not chunk:
                    break
                f.write(chunk)
                left -= len(chunk)
        if left:
            os.remove(tmp)
            self.reply(400)
            return
        os.replace(tmp, dst)
        if dst.endswith('meta.json'):
            print(f'[upload] 세션 완료: {os.path.dirname(dst)}', flush=True)
        self.reply(200)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=8081)
    args = ap.parse_args()
    os.makedirs(ROOT, exist_ok=True)
    print(f'[upload] 0.0.0.0:{args.port} -> {ROOT}', flush=True)
    ThreadingHTTPServer(('0.0.0.0', args.port), Handler).serve_forever()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
