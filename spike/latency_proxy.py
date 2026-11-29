#!/usr/bin/env python3
"""TCP MAVLink proxy with a fixed one-way delay in each direction.

SITL listens on 5760. The proxy listens on 5761, connects upstream to 5760, and
delays every forwarded chunk by --delay-ms. This models a companion link that
adds latency to both setpoints (GCS -> autopilot) and telemetry/EKF input
(autopilot -> companion).

Usage:
    python spike/latency_proxy.py --listen 5761 --upstream 5760 --delay-ms 5
"""

import argparse
import queue
import socket
import threading
import time


class DelayedProxy:
    def __init__(self, listen_port=5761, upstream_port=5760, delay_ms=0.0):
        self.listen_port = listen_port
        self.upstream_port = upstream_port
        self.delay_s = max(0.0, delay_ms) / 1000.0
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread = None
        self._srv = None
        self._client = None
        self._upstream = None

    def start(self, timeout=30.0):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise RuntimeError("latency proxy did not start")
        return self

    def _run(self):
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", self.listen_port))
        self._srv.listen(1)
        self._ready.set()
        try:
            self._client, _ = self._srv.accept()
        except OSError:
            return
        for sock in (self._client,):
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
        deadline = time.time() + 30.0
        while time.time() < deadline and not self._stop.is_set():
            try:
                self._upstream = socket.create_connection(
                    ("127.0.0.1", self.upstream_port), timeout=1
                )
                break
            except OSError:
                time.sleep(0.2)
        if self._upstream is None:
            return
        try:
            self._upstream.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        t1 = threading.Thread(
            target=self._pump, args=(self._client, self._upstream), daemon=True
        )
        t2 = threading.Thread(
            target=self._pump, args=(self._upstream, self._client), daemon=True
        )
        t1.start()
        t2.start()
        t1.join()
        t2.join()

    def _pump(self, src, dst):
        q = queue.Queue()

        def reader():
            while not self._stop.is_set():
                try:
                    data = src.recv(4096)
                except OSError:
                    break
                if not data:
                    break
                q.put((time.monotonic() + self.delay_s, data))
            q.put(None)

        def writer():
            while not self._stop.is_set():
                item = q.get()
                if item is None:
                    break
                release, data = item
                wait = release - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
                try:
                    dst.sendall(data)
                except OSError:
                    break

        rt = threading.Thread(target=reader, daemon=True)
        wt = threading.Thread(target=writer, daemon=True)
        rt.start()
        wt.start()
        rt.join()
        wt.join()

    def stop(self):
        self._stop.set()
        for sock in (self._client, self._upstream, self._srv):
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    sock.close()
                except OSError:
                    pass


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--listen", type=int, default=5761)
    ap.add_argument("--upstream", type=int, default=5760)
    ap.add_argument("--delay-ms", type=float, default=0.0)
    args = ap.parse_args()
    proxy = DelayedProxy(args.listen, args.upstream, args.delay_ms).start()
    print(f"[proxy] 127.0.0.1:{args.listen} -> {args.upstream}, "
          f"{args.delay_ms:g} ms each way", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        proxy.stop()


if __name__ == "__main__":
    main()
