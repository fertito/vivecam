"""Lecture de l'IMU interne du HTC Vive (1re génération) en HID.

Le Vive expose son IMU sur le périphérique USB « Lighthouse FPGA RX »
(VID 0x28de, PID 0x2000). Rapport HID n°0x20, 52 octets :
    uint8 report_id
    3 x { int16 acc[3]; int16 gyro[3]; uint32 time_ticks (48 MHz); uint8 seq }
(format documenté par OpenHMD / libsurvive). Les 3 échantillons forment un
tampon circulaire : on ne traite que ceux dont le numéro de séquence est nouveau.

EXPÉRIMENTAL : l'ouverture peut échouer si un autre programme a l'accès
exclusif (normalement Windows autorise la lecture partagée, SteamVR compris).

Dépendance : pip install hidapi
"""
import struct
import threading
import time

import numpy as np

VALVE_VID = 0x28DE
LIGHTHOUSE_PID = 0x2000
REPORT_ID = 0x20
SAMPLE = struct.Struct("<3h3hIB")


def open_device():
    import hid  # paquet « hidapi »
    devs = [d for d in hid.enumerate(VALVE_VID, LIGHTHOUSE_PID)]
    if not devs:
        raise RuntimeError("IMU du Vive introuvable (VID 28de / PID 2000). Casque branché et allumé ?")
    devs.sort(key=lambda d: (d.get("interface_number", 0) != 0, d.get("interface_number", 0)))
    last = None
    for d in devs:
        try:
            h = hid.device()
            h.open_path(d["path"])
            return h
        except Exception as e:  # essaie l'interface suivante
            last = e
    raise RuntimeError(f"Impossible d'ouvrir l'IMU du Vive : {last}")


class ViveImuReader(threading.Thread):
    """Appelle callback(gyro_tete[rad/s], accel_tete[m/s²], dt[s], t_host) pour chaque échantillon."""

    def __init__(self, callback, imu_to_head=None, accel_range=39.2266, gyro_range=8.726646,
                 tick_hz=48e6):
        super().__init__(daemon=True)
        self.cb = callback
        self.M = np.eye(3) if imu_to_head is None else np.asarray(imu_to_head, float)
        self.acc_scale = accel_range / 32768.0
        self.gyro_scale = gyro_range / 32768.0
        self.tick_hz = tick_hz
        self.running = True
        self.samples = 0
        self.t_last = -1e9  # instant du dernier échantillon
        self.error = None

    def run(self):
        try:
            dev = open_device()
        except Exception as e:
            self.error = e
            print(f"[imu] {e}")
            return
        last_seq, last_tick = None, None
        while self.running:
            data = dev.read(64, 100)
            if not data or data[0] != REPORT_ID or len(data) < 52:
                continue
            t_host = time.perf_counter()
            raw = bytes(data[:52])
            samples = [SAMPLE.unpack_from(raw, 1 + 17 * i) for i in range(3)]
            if last_seq is None:
                newest = max(samples, key=lambda s: s[7])
                last_seq, last_tick = newest[7], newest[6]
                continue
            new = sorted(((s[7] - last_seq) & 0xFF, s) for s in samples)
            new = [s for d, s in new if 0 < d < 128]
            for i, s in enumerate(new):
                dt = ((s[6] - last_tick) & 0xFFFFFFFF) / self.tick_hz
                last_tick, last_seq = s[6], s[7]
                if not 0 < dt < 0.05:
                    continue
                acc = self.M @ (np.array(s[0:3], float) * self.acc_scale)
                gyr = self.M @ (np.array(s[3:6], float) * self.gyro_scale)
                self.samples += 1
                self.t_last = t_host
                self.cb(gyr, acc, dt, t_host - (len(new) - 1 - i) * dt)
        dev.close()

    def stop(self):
        self.running = False
