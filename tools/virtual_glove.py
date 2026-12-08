from __future__ import annotations

import argparse
import math
import socket
import struct
import time

from server.interaction.haptic_encoder import DOWNLINK_MAGIC, UPLINK_MAGIC, crc8_poly07


class VirtualGloveSimulator:
    """
    ESP32-S3 + 2x3 LRA + BNO085 虚拟硬件手套仿真器 (UDP 20B/24B CRC8 协议)
    用于在无真实硬件时完整验证上位机 UDP 收发、航向扫掠、按键事件与 300ms 看门狗保护。
    """

    def __init__(
        self,
        host_ip: str = "127.0.0.1",
        host_port: int = 5506,
        listen_port: int = 5505,
        watchdog_ms: float = 300.0,
    ):
        self.host_addr = (host_ip, host_port)
        self.listen_port = listen_port
        self.watchdog_ms = watchdog_ms

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(("127.0.0.1", listen_port))
        self.bound_port = self.sock.getsockname()[1]

        self.uplink_seq = 0
        self.last_downlink_seq = -1
        self.last_downlink_ts = -1.0
        self.link_alive = False
        self.failsafe_triggered_count = 0
        self.rx_count = 0
        self.latest_rtp_9 = [0] * 9
        self.latest_mode = 0
        self.latest_tremor_mask = 0
        self.vbat_mv = 4080
        self.imu_accuracy = 3

    def close(self) -> None:
        self.sock.close()

    def send_uplink(
        self,
        yaw_deg: float = 0.0,
        btn_event: int = 0,
        vbat_mv: int | None = None,
    ) -> bytes:
        half = math.radians(yaw_deg) * 0.5
        qw, qx, qy, qz = math.cos(half), 0.0, 0.0, math.sin(half)
        self.uplink_seq = (self.uplink_seq + 1) & 0xFF
        bat = self.vbat_mv if vbat_mv is None else vbat_mv
        body = struct.pack(
            "<HBBffffHB",
            UPLINK_MAGIC,
            self.uplink_seq,
            btn_event,
            qw,
            qx,
            qy,
            qz,
            bat,
            self.imu_accuracy,
        )
        pkt = body + struct.pack("<B", crc8_poly07(body))
        self.sock.sendto(pkt, self.host_addr)
        return pkt

    def poll_downlink(self, now_sec: float) -> bool:
        received_any = False
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                break
            if len(data) != 20:
                continue
            if crc8_poly07(data[:19]) != data[19]:
                continue
            magic, seq, mode = struct.unpack("<HBB", data[:4])
            if magic != DOWNLINK_MAGIC:
                continue
            self.last_downlink_seq = seq
            self.latest_mode = mode
            self.latest_rtp_9 = list(data[4:13])
            self.latest_tremor_mask = data[13]
            self.last_downlink_ts = now_sec
            self.link_alive = True
            self.rx_count += 1
            received_any = True

        if self.link_alive and ((now_sec - self.last_downlink_ts) * 1000.0 > self.watchdog_ms):
            self.link_alive = False
            self.latest_rtp_9 = [0] * 9
            self.failsafe_triggered_count += 1
        return received_any


def main() -> None:
    parser = argparse.ArgumentParser(description="TouchWorld Virtual ESP32-S3 Glove Simulator")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--host-port", type=int, default=5506)
    parser.add_argument("--listen-port", type=int, default=5505)
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()

    sim = VirtualGloveSimulator(args.host, args.host_port, args.listen_port)
    print(f"Virtual ESP32-S3 glove listening on UDP :{sim.bound_port} -> host {args.host}:{args.host_port}")
    t0 = time.monotonic()
    last_print = 0.0
    try:
        while (time.monotonic() - t0) < args.duration:
            now = time.monotonic() - t0
            yaw = 32.0 * math.sin(now * 1.4)
            sim.send_uplink(yaw_deg=yaw, btn_event=0)
            sim.poll_downlink(now)
            if now - last_print >= 1.0:
                last_print = now
                print(
                    f"[{now:4.1f}s] yaw={yaw:+5.1f}° rx={sim.rx_count} mode={sim.latest_mode} "
                    f"rtp={sim.latest_rtp_9} tremor=0b{sim.latest_tremor_mask:03b} failsafe={sim.failsafe_triggered_count}"
                )
            time.sleep(0.01)  # 100Hz uplink
    except KeyboardInterrupt:
        pass
    finally:
        sim.close()


if __name__ == "__main__":
    main()
