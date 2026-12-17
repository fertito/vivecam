"""Fusion caméra (+ IMU du casque optionnelle) -> pose de la tête pour SteamVR.

Sans IMU : pose = odométrie visuelle (60 Hz) extrapolée par les vitesses.
Avec IMU : orientation = gyroscope 1 kHz (latence minimale), inclinaison
corrigée par l'accéléromètre, lacet recalé lentement sur la caméra ;
position = caméra, extrapolée par la vitesse.
"""
import bisect
import collections
import math
import threading

import numpy as np

from mathutil import (R_to_q, cv_to_vr, euler_deg_to_R, inv_T, make_T, q_conj, q_from_rotvec,
                      q_from_two_vectors, q_identity, q_mul, q_normalize, q_slerp, q_to_R,
                      q_to_rotvec, twist_angle_about_y, yaw_of)

G = 9.80665
UP = np.array([0.0, 1.0, 0.0])


class ImuOrientationFilter:
    """Filtre complémentaire de type Mahony (axes tête, repère VR)."""

    def __init__(self, tilt_gain=0.5, init_samples=600, history_s=2.0):
        self.kp = tilt_gain
        self.init_samples = init_samples
        self.q = q_identity()
        self.bias = np.zeros(3)
        self.gyro = np.zeros(3)
        self.initialized = False
        self._acc_sum = np.zeros(3)
        self._gyro_sum = np.zeros(3)
        self._gyro_sq = np.zeros(3)
        self._n = 0
        self._hist_t = collections.deque(maxlen=int(history_s * 1100))
        self._hist_q = collections.deque(maxlen=int(history_s * 1100))
        # accélération linéaire (gravité retirée) dans le repère monde IMU, pour l'estime
        self._hist_a = collections.deque(maxlen=int(history_s * 1100))
        self.acc_corr = 1.0  # correction d'échelle de l'accéléromètre (|a| = G au repos)
        # Biais du gyroscope suivi au repos (casque posé) : fenêtres de 1 s dont l'écart-type
        # reste sous REST_STD. Mesuré sur le Vive : 0,12°/s posé, jamais < 0,86°/s porté.
        self.saved_bias = None   # biais d'une session précédente (init casque porté)
        self.bias_source = None  # "repos", "mémoire" ou "approximatif"
        self.on_rest = None      # appelé avec le biais à chaque mesure au repos
        self.rest_count = 0
        self._rest = np.empty((self.REST_N, 6))
        self._rest_n = 0
        self.lock = threading.Lock()

    REST_N = 1000                      # échantillons (1 s)
    REST_STD = math.radians(0.25)      # gyroscope, par axe
    REST_ACC_STD = 0.15                # accéléromètre, m/s²
    REST_MAX_STEP = math.radians(0.5)  # au-delà : rotation lente réelle, pas un biais

    def _track_rest(self, gyro, accel, dt):
        """Accumule une fenêtre de 1 s ; si le casque est posé, réaffine le biais."""
        if not 0 < dt < 0.01:
            self._rest_n = 0
            return
        self._rest[self._rest_n, :3] = gyro
        self._rest[self._rest_n, 3:] = accel
        self._rest_n += 1
        if self._rest_n < self.REST_N:
            return
        self._rest_n = 0
        std = self._rest.std(axis=0)
        if std[:3].max() > self.REST_STD or std[3:].max() > self.REST_ACC_STD:
            return
        err = self._rest[:, :3].mean(axis=0) - self.bias
        # une initialisation approximative peut être fausse de plus de REST_MAX_STEP
        if self.bias_source != "approximatif" and np.linalg.norm(err) > self.REST_MAX_STEP:
            return
        first = self.bias_source != "repos"
        self.bias = self.bias + (1.0 if first else 0.2) * err
        self.bias_source = "repos"
        self.rest_count += 1
        if self.on_rest is not None:
            self.on_rest(self.bias.copy())

    def adjust_bias(self, delta):
        with self.lock:
            self.bias = self.bias + np.asarray(delta, float)

    def add_sample(self, gyro, accel, dt, t):
        gyro = np.asarray(gyro, float)
        accel = np.asarray(accel, float)
        with self.lock:
            if not self.initialized:
                # Le casque doit être immobile pendant ~0,6 s au démarrage.
                self._acc_sum += accel
                self._gyro_sum += gyro
                self._gyro_sq += gyro * gyro
                self._n += 1
                if self._n >= self.init_samples:
                    mean = self._gyro_sum / self._n
                    std = np.sqrt(np.maximum(self._gyro_sq / self._n - mean ** 2, 0))
                    if std.max() > 0.05:  # ça bouge : on recommence
                        self._acc_sum[:] = 0
                        self._gyro_sum[:] = 0
                        self._gyro_sq[:] = 0
                        self._n = 0
                        return
                    if std.max() <= self.REST_STD:
                        self.bias, self.bias_source = mean, "repos"
                    elif self.saved_bias is not None:
                        # casque porté : la moyenne contiendrait le mouvement de la tête
                        self.bias, self.bias_source = self.saved_bias.copy(), "mémoire"
                    else:
                        self.bias, self.bias_source = mean, "approximatif"
                    acc_mean = self._acc_sum / self._n
                    self.acc_corr = G / max(np.linalg.norm(acc_mean), 1e-6)
                    self.q = q_from_two_vectors(acc_mean, UP)
                    self.initialized = True
                return
            self._track_rest(gyro, accel, dt)
            w = gyro - self.bias
            self.gyro = w
            an = np.linalg.norm(accel)
            if 0.85 * G < an < 1.15 * G:
                a = accel / an
                v = q_to_R(self.q).T @ UP  # « haut » estimé, dans le repère tête
                w = w + self.kp * np.cross(a, v)
            self.q = q_normalize(q_mul(self.q, q_from_rotvec(w * dt)))
            self._hist_t.append(t)
            self._hist_q.append(self.q.copy())
            self._hist_a.append(q_to_R(self.q) @ (accel * self.acc_corr) - G * UP)

    def linear_acc_between(self, t0, t1):
        """[(t, accélération linéaire monde IMU)] pour t0 < t <= t1."""
        with self.lock:
            ts = self._hist_t
            i = bisect.bisect_right(ts, t0)
            out = []
            while i < len(ts) and ts[i] <= t1:
                out.append((ts[i], self._hist_a[i]))
                i += 1
            return out

    def latest(self):
        with self.lock:
            return self.q.copy(), self.gyro.copy()

    def angular_speed(self, t0, t1):
        """Vitesse de rotation moyenne (rad/s) de la tête entre t0 et t1."""
        q0, q1 = self.orientation_at(t0), self.orientation_at(t1)
        return float(np.linalg.norm(q_to_rotvec(q_mul(q1, q_conj(q0))))) / max(t1 - t0, 1e-6)

    def orientation_at(self, t):
        with self.lock:
            if not self._hist_t:
                return self.q.copy()
            ts = self._hist_t
            i = bisect.bisect_left(ts, t)
            if i <= 0:
                return self._hist_q[0].copy()
            if i >= len(ts):
                return self._hist_q[-1].copy()
            t0, t1 = ts[i - 1], ts[i]
            a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return q_slerp(self._hist_q[i - 1], self._hist_q[i], a)


class PoseFusion:
    def __init__(self, cfg, imu_filter=None):
        mount = cfg["mount"]
        if "T_head_cam" in mount:  # matrice complète (ex. caméra du Vive, donnée par SteamVR)
            T_head_cam = np.array(mount["T_head_cam"], float)
        else:
            r = mount.get("camera_rotation_deg", {})
            T_head_cam = make_T(euler_deg_to_R(r.get("pitch", 0), r.get("yaw", 0),
                                               r.get("roll", 0)),
                                mount["camera_position_in_head_m"])
        self.T_cam_head = inv_T(T_head_cam)
        self.height = cfg["world"]["standing_height_m"]
        f = cfg.get("fusion", {})
        self.yaw_gain = f.get("yaw_correction_gain", 0.02)
        self.vel_alpha = f.get("velocity_smoothing", 0.35)
        self.pos_alpha = f.get("position_smoothing", 0.7)
        self.max_extrap = cfg["output"].get("max_extrapolation_ms", 60) / 1000.0
        self.pos_timeout = f.get("position_timeout_s", 0.3)
        # Confiance dans la caméra selon la vitesse de rotation (flou de bougé) : pleine
        # sous blur_lo, réduite à blur_min au-delà de blur_hi (degrés/s, IMU requise).
        self.blur_lo, self.blur_hi = f.get("camera_blur_deg_s", [20.0, 60.0])
        self.blur_min = f.get("camera_blur_min_weight", 0.1)
        # Avec l'IMU : gains de correction par la caméra (position sans unité, vitesse en 1/s).
        # 0 = ancien lissage (position_smoothing / velocity_smoothing).
        self.kf_kp = f.get("imu_position_gain", 0.45)
        self.kf_kv = f.get("imu_velocity_gain", 2.0)
        # Chaque image caméra corrige la position d'un coup : marches à 25 Hz visibles dans
        # le casque. Le saut est étalé sur ~correction_smoothing_s (0 = désactivé).
        self.blend_tau = f.get("correction_smoothing_s", 0.08)
        self.o_off = np.zeros(3)
        self.o_t = None
        # Mode IMU seule (camtrack.py --imu-only) : pas de caméra, orientation par l'IMU,
        # position fixe + modèle de cou (yeux à imu_only_neck_m du pivot du cou, repère tête :
        # x droite, y haut, -z devant). null = pas de modèle de cou.
        self.imu_only = False
        self.recenter_manual = False
        self.recenter_last = None      # (instant, nb de mesures au repos) du dernier manuel
        self.recenter_learn = f.get("imu_only_learn_on_recenter", True)
        self.learned_deg_min = None    # dernière dérive apprise (affichage)
        neck = f.get("imu_only_neck_m", [0.0, 0.10, -0.08])
        self.neck = None if neck is None else np.array(neck, float)
        self.t_query = None  # dernier instant demandé par get_pose
        # Avec l'IMU : estime de la position (double intégration de l'accéléromètre) depuis
        # la dernière image caméra. Limitée dans le temps (la dérive croît en t²), puis la
        # position est figée mais reste « valide » pour que SteamVR ne coupe pas le suivi
        # (sinon : écran gris-bleu de perte de suivi). L'orientation suit toujours l'IMU.
        self.dr_max = f.get("imu_dead_reckoning_s", 0.5)
        self.dr_decay = f.get("imu_velocity_decay_s", 1.0)
        # 0 / null = jamais : sans caméra, position figée + orientation IMU indéfiniment.
        self.imu_pos_timeout = f.get("imu_position_timeout_s") or 0.0
        self.dr_t = None
        self.dr_p = np.zeros(3)
        self.dr_v = np.zeros(3)
        self.imu = imu_filter
        self.lock = threading.Lock()
        self.align = None
        self.QW = q_identity()     # monde IMU -> monde VR (lacet)
        self.recenter_req = True
        self.p = np.array([0.0, self.height, 0.0])
        self.q = q_identity()
        self.v = np.zeros(3)
        self.w = np.zeros(3)
        self.t_cam = None
        self.t_cam_ok = -1e9
        # Corrections de dérive (relocalisation) : l'odométrie saute, la sortie non ; l'écart
        # est absorbé progressivement (vitesse limitée) pour ne pas « téléporter » le joueur.
        self.p_off = np.zeros(3)
        self.q_off = q_identity()
        self.slew_tau = max(f.get("relocalization_time_constant_s", 0.25), 1e-3)
        self.slew_m = f.get("relocalization_slew_m_s", 0.15)
        self.slew_rad = math.radians(f.get("relocalization_slew_deg_s", 8.0))
        self.slew_motion = f.get("relocalization_motion_gain", 0.3)
        self.raw_prev = None

    def recenter(self):
        with self.lock:
            self.recenter_req = True
            self.recenter_manual = True

    def _learn_from_recenter(self, q, t):
        """IMU seule : entre deux recentrages manuels, l'utilisateur regarde « devant » ; le
        lacet restant est donc la dérive, d'où le biais à corriger. Ignoré si trop tôt, si
        l'écart est trop grand (autre direction voulue) ou si le casque a été posé entre
        les deux (la mesure au repos est plus précise)."""
        last, self.recenter_last = self.recenter_last, (t, self.imu.rest_count)
        if last is None or not self.recenter_learn:
            return
        dt, yaw = t - last[0], yaw_of(q)
        if dt < 60 or abs(yaw) > math.radians(15) or last[1] != self.imu.rest_count:
            return
        rate = yaw / dt
        # vertical exprimé dans le repère tête ; moitié seulement : le regard « devant » de
        # l'utilisateur n'est précis qu'à quelques degrés
        self.imu.adjust_bias(0.5 * rate * (q_to_R(q).T @ UP))
        self.learned_deg_min = math.degrees(rate) * 60

    def _raw_head(self, T_world_cam_cv):
        """Pose tête (repère VR, avant décalages de correction) d'une pose caméra odométrie."""
        T = self.align @ cv_to_vr(T_world_cam_cv) @ self.T_cam_head
        return T[:3, 3].copy(), R_to_q(T[:3, :3])

    def _imu_ok(self):
        return self.imu is not None and self.imu.initialized

    def _integrate(self, p, v, t0, t1, t_cam_ok):
        """Estime IMU (position, vitesse, repère VR) avancée de t0 à t1, sans rien modifier.
        Retourne (p, v, instant atteint)."""
        Rw = q_to_R(self.QW)
        t = t0
        for ts, a in self.imu.linear_acc_between(t0, t1):
            since = ts - t_cam_ok
            if since > self.dr_max:  # au-delà : position figée
                return p, np.zeros(3), t1
            dt = min(ts - t, 0.01)
            if since > self.max_extrap:  # caméra perdue : on amortit la vitesse
                v = v * math.exp(-dt / self.dr_decay)
            v = v + (Rw @ a) * dt
            p = p + v * dt
            t = ts
        return p, v, t

    def _propagate(self, t_end):
        """Avance l'estime IMU (dr_p, dr_v, repère VR) jusqu'à t_end."""
        if self.dr_t is None or not self._imu_ok():
            return
        self.dr_p, self.dr_v, self.dr_t = self._integrate(self.dr_p, self.dr_v, self.dr_t,
                                                          t_end, self.t_cam_ok)

    def _blend_offset(self, t):
        """Reste du lissage des corrections à l'instant t : (décalage, sa dérivée)."""
        if self.o_t is None or self.blend_tau <= 0:
            return np.zeros(3), np.zeros(3)
        k = math.exp(-max(t - self.o_t, 0.0) / self.blend_tau)
        return self.o_off * k, -self.o_off * k / self.blend_tau

    def rebase_camera_pose(self, t):
        """Après une perte de suivi : pose caméra (repère odométrie, axes CV) à imposer à
        l'odométrie pour qu'elle reparte de la meilleure estimation au lieu de la dernière
        pose connue : orientation de l'IMU, position estimée par l'IMU. None sans IMU."""
        with self.lock:
            if self.align is None or self.recenter_req or self.dr_t is None                     or not self._imu_ok():
                return None
            q_t = q_mul(self.QW, self.imu.orientation_at(t))
            self._propagate(t)
            # l'estime a pu être avancée au-delà de t (envoi à 250 Hz) : on la ramène
            p_t = self.dr_p - self.dr_v * max(self.dr_t - t, 0.0)
            # sortie = (p_brut + p_off, q_off * q_brut)  ->  pose brute visée
            q_raw = q_mul(q_conj(self.q_off), q_t)
            T_head = make_T(q_to_R(q_raw), p_t - self.p_off)
            T_cam_vr = inv_T(self.align) @ T_head @ inv_T(self.T_cam_head)
            # repartir de cette pose sans lissage avec l'ancienne (pas de pic de vitesse)
            self.p, self.q, self.v, self.t_cam = p_t, q_t, self.dr_v.copy(), t
            return cv_to_vr(T_cam_vr)  # (S est sa propre inverse)

    def predict_camera_rotation(self, t):
        """Orientation de la caméra (repère odométrie / carte ArUco, axes CV) prédite par
        l'IMU à l'instant t, ou None (pas d'IMU, ou pas encore aligné sur la caméra).
        Sert d'a priori au calcul de pose : un marqueur seul et petit donne mal son
        inclinaison, ce qui fait « balancer » la position autour de lui."""
        with self.lock:
            if self.align is None or self.recenter_req or not self._imu_ok():
                return None
            q_t = q_mul(self.QW, self.imu.orientation_at(t))
            q_raw = q_mul(q_conj(self.q_off), q_t)
            T_head = make_T(q_to_R(q_raw), np.zeros(3))
            T_cam_vr = inv_T(self.align) @ T_head @ inv_T(self.T_cam_head)
            return cv_to_vr(T_cam_vr)[:3, :3]

    def update_camera(self, t, T_world_cam_cv, ok, T_before_correction=None):
        """t = instant de capture (perf_counter, latence déjà retranchée).
        T_before_correction : pose de cette image AVANT une correction de dérive
        (relocalisation) ; le saut est alors lissé au lieu d'être appliqué d'un coup."""
        if not ok:
            return
        T_head = cv_to_vr(T_world_cam_cv) @ self.T_cam_head
        q_c = R_to_q(T_head[:3, :3])
        p_c = T_head[:3, 3]
        with self.lock:
            if self.recenter_req or self.align is None:
                if self.imu is not None:
                    if not self.imu.initialized:
                        return
                    q_i = self.imu.orientation_at(t)
                    self.QW = q_from_rotvec([0.0, -yaw_of(q_i), 0.0])
                    q_target = q_mul(self.QW, q_i)  # garde tangage/roulis réels
                else:
                    q_target = q_identity()          # on suppose la tête droite
                A = q_to_R(q_mul(q_target, q_conj(q_c)))
                self.align = make_T(A, np.array([0.0, self.height, 0.0]) - A @ p_c)
                self.recenter_req = False
                self.t_cam = None
                self.v[:] = 0
                self.w[:] = 0
                self.p_off[:] = 0
                self.q_off = q_identity()
                self.o_off, self.o_t, self.t_query = np.zeros(3), None, None  # pas de lissage
            elif T_before_correction is not None:
                # même sortie avant/après la correction : l'écart passe dans les décalages
                p_old, q_old = self._raw_head(T_before_correction)
                p_new, q_new = self._raw_head(T_world_cam_cv)
                self.p_off = self.p_off + p_old - p_new
                self.q_off = q_normalize(q_mul(q_mul(self.q_off, q_old), q_conj(q_new)))
                self.raw_prev = None  # la pose brute saute ici : pas une vraie vitesse
            T = self.align @ T_head
            p_raw, q_raw = T[:3, 3].copy(), R_to_q(T[:3, :3])
            if self.t_cam is not None:
                # Résorption des décalages : décroissance exponentielle (constante slew_tau)
                # + vitesse minimale (fin de course) + bonus quand la tête bouge (la
                # correction se voit beaucoup moins pendant un mouvement).
                dt = min(max(t - self.t_cam, 0.0), 0.1)
                decay = math.exp(-dt / self.slew_tau)
                # vitesse réelle de la tête (pose brute, hors correction : sinon la correction
                # elle-même accélérerait la correction)
                spd, rot_spd = 0.0, 0.0
                if self.raw_prev is not None and dt > 0:
                    spd = np.linalg.norm(p_raw - self.raw_prev[0]) / dt
                    rot_spd = np.linalg.norm(q_to_rotvec(q_mul(q_raw, q_conj(self.raw_prev[1])))) / dt
                n = np.linalg.norm(self.p_off)
                if n > 0:
                    step = self.slew_m + self.slew_motion * spd
                    self.p_off = self.p_off * (max(n * decay - step * dt, 0.0) / n)
                rv = q_to_rotvec(self.q_off)
                a = np.linalg.norm(rv)
                if a > 0:
                    step = self.slew_rad + self.slew_motion * rot_spd
                    q_prev = self.q_off
                    self.q_off = q_from_rotvec(rv * (max(a * decay - step * dt, 0.0) / a))
                    if self.imu is not None:
                        # même rotation appliquée au lacet du gyroscope : sinon il ne suivrait
                        # la caméra qu'au rythme lent de yaw_correction_gain
                        d = twist_angle_about_y(q_mul(self.q_off, q_conj(q_prev)))
                        self.QW = q_normalize(q_mul(q_from_rotvec([0.0, d, 0.0]), self.QW))
            self.raw_prev = (p_raw, q_raw)
            p = p_raw + self.p_off
            q = q_normalize(q_mul(self.q_off, q_raw))
            # Tête qui tourne vite : image floue (pose caméra faussée de plusieurs cm), on lui
            # fait moins confiance et l'IMU porte la position le temps du mouvement.
            trust = 1.0
            if self._imu_ok() and self.blur_hi > self.blur_lo:
                spd = math.degrees(self.imu.angular_speed(t - 0.02, t + 0.02))
                x = min(max((spd - self.blur_lo) / (self.blur_hi - self.blur_lo), 0.0), 1.0)
                trust = 1.0 - x * (1.0 - self.blur_min)
            if self.imu is not None:
                # recalage lent du lacet du gyroscope sur celui de la caméra
                q_i = q_mul(self.QW, self.imu.orientation_at(t))
                ang = twist_angle_about_y(q_mul(q, q_conj(q_i)))
                g = self.yaw_gain * trust
                self.QW = q_normalize(q_mul(q_from_rotvec([0.0, g * ang, 0.0]), self.QW))
            if self.t_cam is not None and 0 < t - self.t_cam < 0.25:
                dt = t - self.t_cam
                w_new = q_to_rotvec(q_mul(q, q_conj(self.q))) / dt
                a = self.vel_alpha
                self.w = a * w_new + (1 - a) * self.w
                if self._imu_ok() and self.dr_t is not None and self.kf_kp > 0:
                    # Filtre de Kalman (gains fixes) : position et vitesse portées par
                    # l'accéléromètre depuis l'image précédente, puis corrigées doucement par
                    # la caméra. La vitesse n'est plus la différence de deux positions caméra
                    # bruitées (bruit amplifié ensuite par l'extrapolation de SteamVR).
                    self._propagate(t)
                    p_pred = self.dr_p - self.dr_v * max(self.dr_t - t, 0.0)
                    e = p - p_pred
                    p = p_pred + (self.kf_kp * trust) * e
                    self.v = self.dr_v + (self.kf_kv * trust) * e
                else:
                    alpha = self.pos_alpha * trust
                    p_s = alpha * p + (1 - alpha) * (self.p + self.v * dt)
                    v_new = (p_s - self.p) / dt
                    self.v = a * v_new + (1 - a) * self.v
                    p = p_s
            # sortie (au dernier instant envoyé) avant cette correction, pour l'étaler
            t_q = self.t_query
            before = None
            if self._imu_ok() and self.dr_t is not None and t_q is not None and \
                    self.o_t is not None and self.blend_tau > 0:
                before = self._integrate(self.dr_p, self.dr_v, self.dr_t, t_q,
                                         self.t_cam_ok)[0] + self._blend_offset(t_q)[0]
            self.p, self.q, self.t_cam, self.t_cam_ok = p, q, t, t
            # l'estime IMU repart de la pose caméra
            self.dr_t, self.dr_p, self.dr_v = t, self.p.copy(), self.v.copy()
            if before is not None:
                after = self._integrate(self.dr_p, self.dr_v, t, t_q, t)[0]
                self.o_off, self.o_t = before - after, t_q
            elif self.o_t is None and t_q is not None:
                self.o_off, self.o_t = np.zeros(3), t_q

    def get_pose(self, t_now):
        """Retourne (flags_pose_valide, position_valide, p, q, v, w) ou None."""
        with self.lock:
            imu_ok = self._imu_ok()
            if self.align is None:
                if imu_ok:  # IMU seule (pas de caméra, ou pas encore d'image) : position par
                    # défaut (debout, origine) annoncée valide, sinon SteamVR affiche
                    # l'écran gris-bleu de perte de suivi
                    q, g = self.imu.latest()
                    if self.recenter_req and self.imu_only:
                        if self.recenter_manual:
                            self._learn_from_recenter(q_mul(self.QW, q), t_now)
                            self.recenter_manual = False
                        # recentrage sans caméra : regard actuel = devant (lacet seul)
                        self.QW = q_from_rotvec([0.0, -yaw_of(q), 0.0])
                        self.recenter_req = False
                    q = q_mul(self.QW, q)
                    w = q_to_R(q) @ g
                    p, v = self.p.copy(), np.zeros(3)
                    if self.imu_only and self.neck is not None:
                        # modèle de cou : les yeux tournent autour d'un pivot dans le cou,
                        # au lieu de tourner sur place (plus naturel sans position mesurée)
                        R = q_to_R(q)
                        p = p + R @ self.neck - self.neck
                        v = np.cross(w, R @ self.neck)
                    return True, True, p, q, v, w
                return None
            if imu_ok and self.dr_t is not None:
                # position = dernière pose caméra + estime IMU depuis cette image
                self._propagate(t_now)
                pos_valid = self.imu_pos_timeout <= 0 or (t_now - self.t_cam_ok) < self.imu_pos_timeout
                off, d_off = self._blend_offset(t_now)
                self.t_query = t_now
                p = self.dr_p + off
                # au-delà de imu_dead_reckoning_s, _propagate a déjà figé la position
                v = (self.dr_v + d_off) if pos_valid else np.zeros(3)
            else:
                pos_valid = (t_now - self.t_cam_ok) < self.pos_timeout
                dt = min(max(t_now - self.t_cam, 0.0), self.max_extrap) if pos_valid else 0.0
                v = self.v if pos_valid else np.zeros(3)
                p = self.p + v * dt
            if imu_ok:
                q, g = self.imu.latest()
                q = q_mul(self.QW, q)
                w = q_to_R(q) @ g
            else:
                q = q_mul(q_from_rotvec(self.w * dt), self.q) if pos_valid else self.q
                w = self.w if pos_valid else np.zeros(3)
            return True, pos_valid, p, q, v, w
