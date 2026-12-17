"""CamTrack : tracking de la tête par caméra stéréo, envoyé au driver SteamVR.

    python camtrack.py                      # caméra + (IMU si activée dans config.json)
    python camtrack.py --no-imu             # caméra seule
    python camtrack.py --no-calib --no-imu  # TEST sans calibration (imprécis)
    python camtrack.py --video session.avi  # rejouer un enregistrement
    python camtrack.py --show               # debug : vues gauche|droite, points suivis
                                            # et appariements stéréo
    python camtrack.py --aruco              # UNE caméra haute résolution + marqueurs ArUco
                                            # (calibrate_mono.py d'abord)
    python camtrack.py --aruco --new-map    # oublier la carte des marqueurs
    python camtrack.py --aruco --vive-cam   # caméra frontale du Vive (via SteamVR) + ArUco

Commandes console (taper puis Entrée) :  r = recentrer   q = quitter
"""
import argparse
import json
import os
import socket
import sys
import threading
import time

import cv2
import numpy as np

import protocol

# OpenCL : sur ces petites images le CPU est aussi rapide, et la compilation des noyaux au
# premier appel (ORB, ArUco...) gèlerait le suivi plus d'une seconde.
cv2.ocl.setUseOpenCL(False)
from fusion import ImuOrientationFilter, PoseFusion
from hotkey import start_recenter_hotkey
from place_map import PlaceMap
from serial_out import start_serial
from stereo_camera import StereoCamera
from stereo_vo import StereoRectifier, StereoVO


def sender_loop(fusion, cfg, stop, stats):
    out = cfg["output"]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = (out["host"], out["port"])
    period = 1.0 / out["rate_hz"]
    t_next = time.perf_counter()
    while not stop.is_set():
        now = time.perf_counter()
        r = fusion.get_pose(now)
        if r is not None:
            valid, pos_valid, p, q, v, w = r
            flags = (protocol.FLAG_POSE_VALID if valid else 0) | \
                    (protocol.FLAG_POSITION_VALID if pos_valid else 0)
            try:
                sock.sendto(protocol.pack(now * 1e6, p, q, v, w, flags), addr)
                stats["sent"] += 1
                stats["last"] = (p, q, pos_valid)
            except OSError:
                pass
        t_next += period
        time.sleep(max(0.0, t_next - time.perf_counter()))
        if time.perf_counter() - t_next > 0.1:
            t_next = time.perf_counter()


def console_loop(fusion, stop):
    for line in sys.stdin:
        c = line.strip().lower()
        if c == "r":
            fusion.recenter()
            print("[camtrack] recentrage")
        elif c == "q":
            stop.set()
            break


def draw_debug(gl, gr, vo, ok, info):
    """Vue gauche | droite (rectifiées).
    Gauche : points suivis (vert = suivi OK, rouge = perdu).
    Droite : appariements stéréo de la dernière keyframe (jaune), reliés à leur position
    dans la vue gauche si l'on superpose : sert à vérifier que la stéréo fonctionne.
    Lignes horizontales : après une bonne calibration, un même objet est sur la même ligne."""
    h, w = gl.shape[:2]
    s = 2 if w <= 400 else 1  # agrandir les petites images pour qu'elles restent lisibles
    vl = cv2.cvtColor(gl, cv2.COLOR_GRAY2BGR)
    vr = cv2.cvtColor(gr, cv2.COLOR_GRAY2BGR)
    if s != 1:
        vl = cv2.resize(vl, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
        vr = cv2.resize(vr, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
    for y in range(0, h * s, 40):
        cv2.line(vl, (0, y), (w * s, y), (80, 80, 80), 1)
        cv2.line(vr, (0, y), (w * s, y), (80, 80, 80), 1)
    if vo.track is not None:
        color = (0, 255, 0) if ok else (0, 0, 255)
        for x, y in vo.track:
            cv2.circle(vl, (int(x * s), int(y * s)), 2, color, -1)
    if vo.kf_matches is not None:
        pl, pr = vo.kf_matches
        for (xl, yl), (xr, yr) in zip(pl, pr):
            # trait = disparité : du point de la vue gauche vers sa correspondance à droite
            cv2.line(vr, (int(xl * s), int(yl * s)), (int(xr * s), int(yr * s)), (0, 140, 255), 1)
            cv2.circle(vr, (int(xr * s), int(yr * s)), 2, (0, 255, 255), -1)
    view = cv2.hconcat([vl, vr])
    cv2.line(view, (w * s, 0), (w * s, h * s), (255, 255, 255), 1)
    n_kf = 0 if vo.kf_matches is None else len(vo.kf_matches[0])
    txt = (f"{'SUIVI' if ok else 'PERDU'}  suivis {info['tracked']}  inliers {info['inliers']}"
           f"  stereo kf {n_kf}{'  [KF]' if info['keyframe'] else ''}")
    cv2.rectangle(view, (0, 0), (w * s, 28), (0, 0, 0), -1)
    cv2.putText(view, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (0, 255, 0) if ok else (0, 0, 255), 1)
    cv2.putText(view, "GAUCHE", (8, h * s - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.putText(view, "DROITE", (w * s + 8, h * s - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 0), 1)
    return view


class StereoPipeline:
    """Caméra stéréo + odométrie visuelle + carte de lieux (mode par défaut)."""

    def __init__(self, a, cfg, cfg_dir):
        cc = cfg["camera"]
        # Chemin de calibration relatif au dossier de config.json (pas au dossier courant).
        calib = os.path.join(cfg_dir, cc["calibration"])
        self.cam = StereoCamera(cc["index"], cc["width"], cc["height"], cc["fps"], cc["backend"],
                                cc["swap_left_right"], cc["exposure"], a.video,
                                index_right=cc.get("index_right"))
        cam = self.cam
        view_size = (cam.width // 2, cam.height)
        if a.no_calib:
            rect = StereoRectifier.nominal(view_size, a.hfov, a.baseline)
            print("[camtrack] ATTENTION : mode --no-calib (TEST) : pas de calibration, "
                  "distances et stabilité non fiables. Ne pas utiliser en jeu.")
        else:
            if not os.path.exists(calib):
                raise SystemExit(f"[camtrack] Calibration introuvable : {calib}\n"
                                 "  Lancez calibrate_stereo.py, ou --no-calib pour un test.")
            rect = StereoRectifier(calib, view_size)
            w, h = view_size
            cx, cy = rect.K[0, 2], rect.K[1, 2]
            if not (0.25 * w < cx < 0.75 * w and 0.25 * h < cy < 0.75 * h and rect.f < 2.5 * w):
                raise SystemExit(
                    f"[camtrack] Calibration invalide ({calib}) : focale rectifiée {rect.f:.0f}px, "
                    f"centre ({cx:.0f}, {cy:.0f}) pour une image {w}x{h}.\n"
                    "  Les images rectifiées seraient inexploitables (suivi à 0 %). Refaites "
                    "calibrate_stereo.py avec des vues variées, ou utilisez --no-calib.")
        self.rect = rect
        print(f"[camtrack] {cam.width // 2}x{cam.height} par vue, focale {rect.f:.0f}px, "
              f"base {rect.baseline * 1000:.1f} mm")
        vc = cfg["vo"]
        scaled = StereoVO.params_for_width(view_size[0])
        if scaled:
            print(f"[camtrack] paramètres VO adaptés à {view_size[0]} px : {scaled}")
        self.vo = StereoVO(rect.K, rect.baseline, max_features=vc["max_features"],
                           min_inliers=vc["min_inliers"], kf_translation=vc["kf_translation"],
                           kf_rotation_deg=vc["kf_rotation_deg"], max_depth=vc["max_depth"],
                           clahe=vc["clahe"],
                           # Sans rectification, les vues ne sont pas parfaitement alignées.
                           max_epipolar_err=4.0 if a.no_calib else 1.5,
                           **scaled)
        rc = cfg.get("relocalization", {})
        self.pmap = None
        if rc.get("enabled", True):
            self.pmap = PlaceMap(self.vo, view_size[0], max_places=rc.get("max_places", 300),
                                 min_inliers=rc.get("min_inliers", 30))
        self.reloc_every = max(1, int(rc.get("every_n_frames", 6)))
        self.last_segment = self.vo.segment
        self.n_rebase, self.n_frame, self.after_loss_until = 0, 0, 0.0
        self.last = None

    def process(self, r, t_c, fusion):
        vo, pmap = self.vo, self.pmap
        _, left, right, _ = r
        gl, gr = self.rect.rectify(left, right)
        ok, T, info = vo.process(gl, gr)
        T_before = None
        if ok and info["segment"] != self.last_segment:
            # Reprise après une perte : l'odométrie est repartie de la dernière pose
            # connue ; on lui impose la pose estimée par l'IMU pendant la perte.
            self.last_segment = info["segment"]
            T_pred = fusion.rebase_camera_pose(t_c)
            if T_pred is not None:
                vo.rebase(T_pred)
                T = vo.pose
                self.n_rebase += 1
            self.after_loss_until = t_c + 2.0
        if ok and pmap is not None:
            after_loss = t_c < self.after_loss_until
            self.n_frame += 1
            if after_loss or self.n_frame % self.reloc_every == 0:
                C = pmap.relocalize(vo.frame[0], T, t_c, after_loss=after_loss)
                if C is not None:  # lieu connu reconnu : on annule la dérive
                    T_before = T
                    vo.apply_correction(C)
                    T = vo.pose
                    self.after_loss_until = 0.0
            if info["keyframe"]:
                pmap.maybe_add(vo.frame[0], vo.frame[1], T, t_c)
        fusion.update_camera(t_c, T, ok, T_before)
        self.last = (gl, gr, ok, info)
        return ok

    def debug_view(self):
        gl, gr, ok, info = self.last
        return draw_debug(gl, gr, self.vo, ok, info)

    def status(self):
        pm = self.pmap
        return (f"points {self.last[3]['tracked']}, reprises {self.n_rebase}, "
                f"lieux {0 if pm is None else len(pm.places)}, "
                f"corrections {0 if pm is None else pm.corrections}")


def scale_intrinsics(K, w, h, new_w, new_h):
    """Calibration faite à w x h, caméra ouverte à new_w x new_h (même champ, image
    réduite) : seules la focale et le centre changent, la distorsion reste la même."""
    sx, sy = new_w / w, new_h / h
    if abs(sx - sy) > 0.01:
        raise SystemExit(f"[camtrack] aruco.resolution {new_w}x{new_h} n'a pas les mêmes "
                         f"proportions que la calibration ({w}x{h}) : refaites "
                         f"calibrate_mono.py --width {new_w} --height {new_h}")
    K = np.array(K, float)
    K[0, 0] *= sx
    K[1, 1] *= sy
    K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5  # centres de pixels
    K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    print(f"[camtrack] calibration {w}x{h} mise à l'échelle pour {new_w}x{new_h}")
    return K, new_w, new_h


class ArucoPipeline:
    """Une seule caméra (haute résolution, calibrée par calibrate_mono.py) + marqueurs ArUco."""

    def __init__(self, a, cfg, cfg_dir):
        from aruco_tracker import ArucoTracker
        ac = cfg.get("aruco", {})
        if getattr(a, "vive_cam", False) and not a.video:
            # Caméra du Vive : images déjà corrigées par SteamVR ; focale et position sur le
            # casque fournies par SteamVR (remplacent la section mount de config.json).
            from vive_camera import ViveCamera
            try:
                self.cam = ViveCamera()
            except RuntimeError as e:
                raise SystemExit(f"[camtrack] {e}")
            K, D, w, h = self.cam.K, self.cam.D, self.cam.width, self.cam.height
            cfg["mount"] = {"T_head_cam": self.cam.T_head_cam.tolist()}
        else:
            calib = os.path.join(cfg_dir, ac.get("calibration", "mono_calib.npz"))
            if not os.path.exists(calib):
                raise SystemExit(f"[camtrack] Calibration mono introuvable : {calib}\n"
                                 "  Lancez d'abord :  python calibrate_mono.py")
            c = np.load(calib)
            K, D, w, h = c["K"], c["D"], int(c["width"]), int(c["height"])
            res = ac.get("resolution")
            if res and tuple(res) != (w, h):
                K, w, h = scale_intrinsics(K, w, h, int(res[0]), int(res[1]))
            index = ac.get("camera_index")
            if index is None:
                index = cfg["camera"]["index"]
            self.cam = StereoCamera(index, w, h, ac.get("fps", 30), cfg["camera"]["backend"],
                                    exposure=ac.get("exposure"), video_file=a.video, mono=True)
        if (self.cam.width, self.cam.height) != (w, h):
            self.cam.close()
            raise SystemExit(f"[camtrack] La caméra donne {self.cam.width}x{self.cam.height}, "
                             f"la calibration est en {w}x{h} : refaites calibrate_mono.py")
        map_path = os.path.join(cfg_dir, ac.get("map", "aruco_map.json"))
        if a.new_map and os.path.exists(map_path):
            os.replace(map_path, map_path + ".old")
            print(f"[aruco] ancienne carte sauvegardée dans {map_path}.old")
        size = ac.get("marker_size_m", 0.15)
        dictionary = ac.get("dictionary", "DICT_4X4_50")
        # A priori d'orientation de l'IMU : stabilise la pose avec un seul petit marqueur
        # (sinon la position « balance » autour de lui). 0 / null = désactivé.
        self.imu_prior_deg = ac.get("imu_prior_deg", 1.0) or 0.0
        self.tracker = ArucoTracker(K, D, size, dictionary, map_path,
                                    learn=ac.get("learn", True),
                                    min_marker_px=ac.get("min_marker_px", 40),
                                    prior_deg=self.imu_prior_deg or 1.0)
        print(f"[camtrack] mode ArUco : {w}x{h}, focale {K[0, 0]:.0f}px, "
              f"marqueurs {dictionary} de {size * 100:.1f} cm")
        self.regain_s = ac.get("smooth_regain_after_s", 0.15)
        self.t_last_ok = None
        self.lost = True
        self.n_regain = 0
        self.last = None
        self.last_ids_seen = set()

    def process(self, r, t_c, fusion):
        _, frame, _, _ = r
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        R_prior = fusion.predict_camera_rotation(t_c) if self.imu_prior_deg > 0 else None
        ok, T, info = self.tracker.process(gray, R_prior)
        self.last_ids_seen = set(self.tracker.last_ids)
        T_before = None
        if ok and self.lost and self.t_last_ok is not None \
                and t_c - self.t_last_ok > self.regain_s:
            # Marqueurs retrouvés après une perte : la pose estimée par l'IMU pendant la perte
            # diffère un peu de celle des marqueurs ; l'écart est résorbé en douceur.
            T_before = fusion.rebase_camera_pose(t_c)
            self.n_regain += T_before is not None
        if ok:
            fusion.update_camera(t_c, T, True, T_before)
            self.t_last_ok = t_c
        self.lost = not ok
        self.last = (frame, ok, info)
        return ok

    def close(self):
        if self.tracker.dirty:
            self.tracker.save()  # carte affinée pendant la session

    def debug_view(self):
        frame, ok, info = self.last
        img = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        self.tracker.draw(img)
        s = min(1.0, 960 / img.shape[1])
        if s < 1:
            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        txt = (f"{'SUIVI' if ok else 'PERDU'}  vus {info['seen']}  utilises {info['used']}  "
               f"carte {len(self.tracker.markers)}")
        cv2.rectangle(img, (0, 0), (img.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(img, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0) if ok else (0, 0, 255), 1)
        return img

    def status(self):
        info = self.last[2]
        tr = self.tracker
        learning = ", ".join(f"{k}: {v}" for k, v in sorted(tr.learn_state.items())
                             if k not in tr.markers and k in self.last_ids_seen)
        return (f"marqueurs vus {info['seen']} utilisés {info['used']}, "
                f"carte {len(self.tracker.markers)}"
                + (f" (apprentissage {learning})" if learning else "")
                + f", reprises {self.n_regain}"
                + (f", a priori IMU ignoré {tr.n_prior_rejected}" if tr.n_prior_rejected else ""))


def remember_bias(imu_filter, path):
    """Biais du gyroscope conservé d'une session à l'autre (imu_bias.json)."""
    try:
        with open(path, encoding="utf-8") as f:
            b = np.array(json.load(f)["gyro_bias_rad_s"], float)
        if b.shape == (3,) and np.all(np.abs(b) < 0.1):
            imu_filter.saved_bias = b
    except (OSError, ValueError, KeyError, TypeError):
        pass
    last = [-1e9]

    def save(bias):
        if time.perf_counter() - last[0] < 10:
            return
        last[0] = time.perf_counter()
        try:
            with open(path + ".tmp", "w", encoding="utf-8") as f:
                json.dump({"gyro_bias_rad_s": bias.tolist()}, f)
            os.replace(path + ".tmp", path)
        except OSError:
            pass

    imu_filter.on_rest = save


def setup_imu(cfg, a):
    if not cfg["imu"]["enabled"] or a.no_imu:
        return None, None
    from vive_imu import ViveImuReader
    ic = cfg["imu"]
    imu_filter = ImuOrientationFilter(tilt_gain=ic["tilt_gain"])
    remember_bias(imu_filter, os.path.join(os.path.dirname(os.path.abspath(a.config)),
                                           "imu_bias.json"))
    imu_reader = ViveImuReader(imu_filter.add_sample, ic["imu_to_head"], ic["accel_range"],
                               ic["gyro_range"], ic["tick_hz"])
    imu_reader.start()
    # Sans données IMU, la fusion attendrait indéfiniment son initialisation (aucune pose
    # envoyée) : on repasse en caméra seule si l'IMU ne répond pas.
    t_wait = time.perf_counter()
    while imu_reader.samples == 0 and imu_reader.error is None \
            and time.perf_counter() - t_wait < 2.0:
        time.sleep(0.05)
    if imu_reader.samples == 0:
        print("[camtrack] ATTENTION : IMU du Vive indisponible "
              f"({imu_reader.error or 'aucune donnée'}) -> caméra seule")
        imu_reader.stop()
        return None, None
    print("[camtrack] IMU du Vive : restez immobile 1 s pour l'initialisation...")
    return imu_filter, imu_reader


def run_imu_only(a, cfg):
    """Sans caméra : l'IMU donne l'orientation, la position reste fixe (modèle de cou).
    Le lacet du gyroscope dérive lentement sans caméra pour le corriger : 'r' recentre."""
    imu_filter, imu_reader = setup_imu(cfg, a)
    if imu_filter is None:
        raise SystemExit("[camtrack] --imu-only : IMU du Vive indisponible (SteamVR lancé, "
                         "casque branché et réveillé ?)")
    fusion = PoseFusion(cfg, imu_filter)
    fusion.imu_only = True
    stop = threading.Event()
    stats = {"sent": 0, "last": None}
    threading.Thread(target=sender_loop, args=(fusion, cfg, stop, stats), daemon=True).start()
    threading.Thread(target=console_loop, args=(fusion, stop), daemon=True).start()
    hk = start_recenter_hotkey(cfg, fusion)
    ser = start_serial(a, cfg, fusion, stats, imu_filter, imu_reader)
    print("[camtrack] mode IMU seule (pas de caméra, position fixe). "
          "'r'+Entrée = recentrer, 'q'+Entrée = quitter")
    t_stat = time.perf_counter()
    try:
        while not stop.wait(0.2):
            dt = time.perf_counter() - t_stat
            if dt > 2.0:
                init = "" if imu_filter.initialized else " (init…)"
                print(f"[camtrack] imu={imu_reader.samples / dt:.0f}Hz{init}, "
                      f"envoi {stats['sent'] / dt:.0f} Hz, biais : {imu_filter.bias_source}"
                      f" ({imu_filter.rest_count} mesures au repos)"
                      + ("" if fusion.learned_deg_min is None else
                         f", dérive apprise {fusion.learned_deg_min:+.2f}°/min"))
                imu_reader.samples = 0
                stats["sent"] = 0
                t_stat = time.perf_counter()
    except KeyboardInterrupt:
        pass
    stop.set()
    if ser:
        ser.stop()
    if hk:
        hk.stop()
    imu_reader.stop()


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--config", default=os.path.join(here, "config.json"))
    ap.add_argument("--video", default=None)
    ap.add_argument("--no-imu", action="store_true")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--aruco", action="store_true",
                    help="une seule caméra haute résolution + marqueurs ArUco (section "
                         "'aruco' de config.json ; lancez calibrate_mono.py d'abord)")
    ap.add_argument("--vive-cam", action="store_true",
                    help="avec --aruco : caméra frontale du Vive, lue par SteamVR (SteamVR "
                         "lancé, caméra activée ; voir vive_camera.py)")
    ap.add_argument("--imu-only", action="store_true",
                    help="sans caméra : orientation par l'IMU du Vive, position fixe avec un "
                         "modèle de cou (fusion.imu_only_neck_m) ; 'r' = recentrer le regard")
    ap.add_argument("--serial", nargs="?", const="config", default=None, metavar="PORT",
                    help="envoie l'orientation de la tête au convertisseur PPM (Bluepill, "
                         "voir bluepill_ppm/) s'il est branché ; PORT (ex. COM5) facultatif, "
                         "sinon serial.port de config.json (auto)")
    ap.add_argument("--new-map", action="store_true",
                    help="avec --aruco : repartir d'une carte de marqueurs vide")
    ap.add_argument("--no-calib", action="store_true",
                    help="TEST : ignorer stereo_calib.npz (modèle idéal, suivi imprécis)")
    ap.add_argument("--hfov", type=float, default=90.0,
                    help="avec --no-calib : champ horizontal d'une vue (degrés)")
    ap.add_argument("--baseline", type=float, default=0.06,
                    help="avec --no-calib : distance entre objectifs (m)")
    a = ap.parse_args()
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    cfg_dir = os.path.dirname(os.path.abspath(a.config))

    if a.vive_cam and not a.aruco:
        raise SystemExit("[camtrack] --vive-cam ne marche qu'avec --aruco (une seule caméra)")
    if a.imu_only:
        if a.no_imu or not cfg["imu"]["enabled"]:
            raise SystemExit("[camtrack] --imu-only demande l'IMU (imu.enabled, sans --no-imu)")
        return run_imu_only(a, cfg)
    pipe = ArucoPipeline(a, cfg, cfg_dir) if a.aruco else StereoPipeline(a, cfg, cfg_dir)
    cam = pipe.cam
    imu_filter, imu_reader = setup_imu(cfg, a)

    fusion = PoseFusion(cfg, imu_filter)
    stop = threading.Event()
    stats = {"sent": 0, "last": None}
    threading.Thread(target=sender_loop, args=(fusion, cfg, stop, stats), daemon=True).start()
    threading.Thread(target=console_loop, args=(fusion, stop), daemon=True).start()
    hk = start_recenter_hotkey(cfg, fusion)
    ser = start_serial(a, cfg, fusion, stats, imu_filter, imu_reader)
    print("[camtrack] en marche. 'r'+Entrée = recentrer, 'q'+Entrée = quitter")

    latency_ms = cfg["camera"]["latency_ms"]
    if a.aruco:
        latency_ms = cfg.get("aruco", {}).get("latency_ms", latency_ms)
        if a.vive_cam:
            latency_ms = cfg.get("aruco", {}).get("vive_latency_ms", latency_ms)
    latency = latency_ms / 1000.0
    seq, n, n_ok, t_proc, t_stat = -1, 0, 0, 0.0, time.perf_counter()
    try:
        while not stop.is_set():
            r = cam.read(seq)
            if r is None:
                if a.video:
                    break
                continue
            seq, t_cap = r[0], r[3]
            t0 = time.perf_counter()
            ok = pipe.process(r, t_cap - latency, fusion)
            t_proc += time.perf_counter() - t0
            n += 1
            n_ok += ok
            if a.show:
                cv2.imshow("camtrack", pipe.debug_view())
                k = cv2.waitKey(1) & 0xFF
                if k == ord("r"):
                    fusion.recenter()
                elif k in (ord("q"), 27):
                    break
            dt = time.perf_counter() - t_stat
            if dt > 2.0:
                last = stats["last"]
                pos = "—" if last is None else "(%.2f, %.2f, %.2f)" % tuple(last[0])
                imu_txt = ""
                if imu_reader is not None:
                    imu_txt = f" imu={imu_reader.samples / dt:.0f}Hz" + \
                              ("" if imu_filter.initialized else " (init…)")
                    imu_reader.samples = 0
                print(f"[camtrack] cam {n / dt:.0f} fps, suivi {100 * n_ok / max(n, 1):.0f}%, "
                      f"{1000 * t_proc / max(n, 1):.1f} ms/img, envoi {stats['sent'] / dt:.0f} Hz"
                      f"{imu_txt}, {pipe.status()}, tête {pos}")
                n = n_ok = 0
                t_proc = 0.0
                stats["sent"] = 0
                t_stat = time.perf_counter()
    except KeyboardInterrupt:
        pass
    stop.set()
    if ser:
        ser.stop()
    if hk:
        hk.stop()
    if imu_reader:
        imu_reader.stop()
    if hasattr(pipe, "close"):
        pipe.close()
    cam.close()


if __name__ == "__main__":
    main()
