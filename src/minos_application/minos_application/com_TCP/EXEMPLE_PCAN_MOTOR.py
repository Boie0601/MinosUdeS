import struct

import can

# ---- Configuration ----
CHANNEL = "can0"  # adapt to your interface, e.g., "pcan", "socketcan", "ixxat"
BITRATE = 1_000_000  # AK driver default
NODE_ID = 1  # your motor's CAN ID
CAN_PACKET_SET_RPM = 3  # speed mode selector from the manual


# Optional helper: convert mechanical RPM to ERPM (requires your motor's pole pairs)
def mech_rpm_to_erpm(mech_rpm: float, pole_pairs: int) -> int:
    """
    ERPM = mechanical_rpm * pole_pairs
    Returns an int ERPM suitable for the driver (clamped to [-100000, 100000]).
    """
    erpm = int(round(mech_rpm * pole_pairs))
    return max(-100_000, min(100_000, erpm))


def send_erpm(bus: can.BusABC, node_id: int, erpm: int) -> None:
    """
    Sends a speed command in ERPM (electrical RPM) to the motor.
    Data is a big-endian int32. Extended CAN ID = (mode << 8) | node_id.
    """
    arb_id = (CAN_PACKET_SET_RPM << 8) | (node_id & 0xFF)
    data = struct.pack(">i", int(erpm))  # big-endian int32
    msg = can.Message(arbitration_id=arb_id, is_extended_id=True, data=data)
    bus.send(msg)


if __name__ == "__main__":
    # Create a bus (example for SocketCAN on Linux; adjust for your adapter)
    bus = can.interface.Bus(channel=CHANNEL, bustype="socketcan", bitrate=BITRATE)

    # Example 1: send a direct ERPM command (+3000 ERPM)
    send_erpm(bus, NODE_ID, 3000)

    # Example 2: send 500 mechanical RPM for a motor with 7 pole pairs (14 poles)
    erpm = mech_rpm_to_erpm(mech_rpm=500, pole_pairs=7)
    send_erpm(bus, NODE_ID, erpm)
