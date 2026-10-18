#!/usr/bin/env python3
"""Fake PLC: connects as a TCP client to plc_com (which is the server).
  - connects to PORT_recv (2005): sends motor/state frames at 20 Hz (plc_com reads these)
  - connects to PORT_send (2000): receives '>iiB' command frames (plc_com writes these)
Usage: python3 fake_plc.py [--host 192.168.0.2] [--emergency] [--state 2]
Keys (live): 0/1/2 = set state, e = toggle emergency, h = help, q = quit
Reconnects automatically, so you can restart plc_com to test shutdown/rebind.
"""
import argparse, socket, struct, sys, threading, time
import termios
import tty
import select

FMT = ">hhhhbBhhhhbBB"  # same as plc_com.process_plc_data (21 bytes)

STATE_NAMES = {0: "Arret_Urgence", 1: "Stop", 2: "Start"}
HELP = ("Touches: 0=Arret_Urgence  1=Stop  2=Start  "
        "e=toggle urgence  h=aide  q=quitter")


class Shared:
    """State shared between the keyboard thread and the TX thread."""
    def __init__(self, state, emergency):
        self.state = state
        self.emergency = emergency
        self.lock = threading.Lock()


def log(msg):
    sys.stdout.write(msg + "\n")
    sys.stdout.flush()


def connect(host, port):
    while True:
        try:
            s = socket.create_connection((host, port), timeout=2)
            s.settimeout(None)
            log(f"[fake_plc] connecté à {host}:{port}")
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
                    l, r, st = struct.unpack(">iiB", buf[:9])
                    buf = buf[9:]
                    log(f"[fake_plc] CMD erpm L={l} R={r} state={st}")
        except OSError:
            pass
        log(f"[fake_plc] port {port} fermé, reconnexion...")
        s.close()


def tx_loop(host, port, shared):  # sends status frames to plc_com
    pos = 0
    while True:
        s = connect(host, port)
        try:
            while True:
                pos = (pos + 1) % 360
                with shared.lock:
                    em = 1 if shared.emergency else 0
                    state = shared.state
                frame = struct.pack(FMT, 1, pos, 0, 0, 25, em,
                                    2, pos, 0, 0, 25, em, state)
                s.sendall(frame)
                time.sleep(0.05)
        except OSError:
            pass
        log(f"[fake_plc] port {port} fermé, reconnexion...")
        s.close()


def read_key():
    r, _, _ = select.select([sys.stdin], [], [], 0.1)
    return sys.stdin.read(1) if r else None


def keyboard_loop(shared):
    log(HELP)
    while True:
        k = read_key()
        if k is None:
            continue
        k = k.lower()
        if k in ("0", "1", "2"):
            with shared.lock:
                shared.state = int(k)
            log(f"[fake_plc] state -> {k} ({STATE_NAMES[int(k)]})")
        elif k == "e":
            with shared.lock:
                shared.emergency = not shared.emergency
                v = shared.emergency
            log(f"[fake_plc] emergency -> {int(v)}")
        elif k in ("h", "?"):
            log(HELP)
        elif k in ("q", "\x03"):  # q or Ctrl+C
            return


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.0.2")
    p.add_argument("--emergency", action="store_true")
    p.add_argument("--state", type=int, default=2, choices=[0, 1, 2],
                   help="0=Arret_Urgence 1=Stop 2=Start")
    a = p.parse_args()

    shared = Shared(a.state, a.emergency)
    threading.Thread(target=rx_loop, args=(a.host, 2000), daemon=True).start()
    threading.Thread(target=tx_loop, args=(a.host, 2005, shared), daemon=True).start()

    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        keyboard_loop(shared)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)