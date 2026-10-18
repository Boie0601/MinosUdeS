#!/usr/bin/env python3
"""Fake PLC: connects as a TCP client to plc_com (which is the server).
  - connects to PORT_recv (2005): sends motor/state frames at 20 Hz (plc_com reads these)
  - connects to PORT_send (2000): receives '>iiB' command frames (plc_com writes these)
Usage: python3 fake_plc.py [--host 192.168.0.2] [--emergency] [--state 2]
Reconnects automatically, so you can restart plc_com to test shutdown/rebind.
"""
import argparse, socket, struct, threading, time

FMT = ">hhhhbBhhhhbBB"  # same as plc_com.process_plc_data (21 bytes)

def connect(host, port):
    while True:
        try:
            s = socket.create_connection((host, port), timeout=2)
            s.settimeout(None)
            print(f"[fake_plc] connecté à {host}:{port}")
            return s
        except OSError:
            time.sleep(0.5)

def rx_loop(host, port):  # reads commands sent by plc_com
    while True:
        s = connect(host, port)
        buf = b""
        try:
            while True:
                d = s.recv(4096)
                if not d:
                    break
                buf += d
                while len(buf) >= 9:
                    l, r, st = struct.unpack(">iiB", buf[:9]); buf = buf[9:]
                    print(f"[fake_plc] CMD erpm L={l} R={r} state={st}")
        except OSError:
            pass
        print(f"[fake_plc] port {port} fermé, reconnexion...")
        s.close()

def tx_loop(host, port, a):  # sends status frames to plc_com
    pos = 0
    while True:
        s = connect(host, port)
        try:
            while True:
                pos = (pos + 1) % 360
                em = 1 if a.emergency else 0
                frame = struct.pack(FMT, 1, pos, 0, 0, 25, em,
                                    2, pos, 0, 0, 25, em, a.state)
                s.sendall(frame)
                time.sleep(0.05)
        except OSError:
            pass
        print(f"[fake_plc] port {port} fermé, reconnexion...")
        s.close()

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.0.2")
    p.add_argument("--emergency", action="store_true")
    p.add_argument("--state", type=int, default=2, help="0=Arret_Urgence 1=Stop 2=Start")
    a = p.parse_args()
    threading.Thread(target=rx_loop, args=(a.host, 2000), daemon=True).start()
    threading.Thread(target=tx_loop, args=(a.host, 2005, a), daemon=True).start()
    try:
        while True: time.sleep(1)
    except KeyboardInterrupt:
        pass