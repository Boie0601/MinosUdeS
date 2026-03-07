#!/usr/bin/env python3
import socket
import struct
import time

PLC_IP, PLC_PORT = "192.168.0.10", 20000


def pack_frame(msg_type: int, seq: int, payload: bytes) -> bytes:
    body = struct.pack("!BH", msg_type, seq) + payload
    return struct.pack("!H", len(body)) + body


def recv_exact(s, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = s.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("PLC closed")
        buf.extend(chunk)
    return bytes(buf)


def recv_frame(s):
    hdr = recv_exact(s, 2)
    (length,) = struct.unpack("!H", hdr)
    body = recv_exact(s, length)
    mtype, seq = struct.unpack("!BH", body[:3])
    return mtype, seq, body[3:]


def send_speed_cmd(s, seq, enable_m1, enable_m2, spd1_rpm, spd2_rpm):
    flags = (1 if enable_m1 else 0) | (2 if enable_m2 else 0)
    payload = struct.pack("!Bff", flags, float(spd1_rpm), float(spd2_rpm))
    s.sendall(pack_frame(0x20, seq, payload))


def main():
    seq = 0
    backoff = 0.5
    while True:
        try:
            with socket.create_connection((PLC_IP, PLC_PORT), timeout=5) as s:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(0.1)
                last_cmd = last_hb = 0.0
                while True:
                    now = time.time()
                    # Cmd en continu (20 ms)
                    if now - last_cmd >= 0.020:
                        send_speed_cmd(s, seq & 0xFFFF, True, True, 1200.0, 900.0)
                        seq += 1
                        last_cmd = now
                    # Heartbeat (2 s)
                    if now - last_hb >= 2.0:
                        s.sendall(pack_frame(0x01, seq & 0xFFFF, b""))
                        seq += 1
                        last_hb = now
                    # Lire Etat quand dispo
                    try:
                        mtype, rseq, payload = recv_frame(s)
                        if mtype == 0x40:  # Etat
                            plc_error, safety_stop, err = struct.unpack(
                                "!BBH", payload[:4]
                            )
                            print(
                                f"Etat: error={plc_error}, safety_stop={safety_stop}, code={err}"
                            )
                    except socket.timeout:
                        pass
        except Exception as e:
            print("Reconnexion dans %.1fs:" % backoff, e)
            time.sleep(backoff)
            backoff = min(5.0, backoff * 2)


if __name__ == "__main__":
    main()
