import os
import time
import csv
from collections import deque
import numpy as np
import RPi.GPIO as GPIO
from AlphaBot2 import AlphaBot2
from TRSensors import TRSensor

# ==============================================================================
# 1. PARAMETRI DE CONFIGURARE NP-PID SI HARDWARE
# ==============================================================================
FISIER_MODEL = "model_nnarmax.npz"   # Accepta .npz, .zip sau folder cu fisiere .npy
FISIER_LOG = "log_nppid.csv"

TS = 0.02                 # Perioada de esantionare: 20 ms (50 Hz)
VITEZA_BAZA = 28.0        # Viteza de croaziera (PWM: 28, 35 sau 45)
PWM_NORM_SCALE = 50.0     # Factorul de normalizare folosit la antrenare
POS_CENTER = 2000.0       # Pozitia centrala pe bara de 5 senzori IR (0..4000)
REF_POS = 2000.0          # Referinta dorita (centrul liniei)

# Parametrii predictorului si optimizatorului NP-PID
ORIZONT_PRED = 5          # Np: orizontul de predictie (5 pasi = 100 ms)
LAMBDA_DU = 0.08          # Penalizarea variatiei comenzii (du^2)
ETA_Q = 0.0000            # Rata de invatare (pune 0.0 la primul test pentru PID fix)
DU_MAX = 0.60             # Variatia maxima admisa a comenzii normalizate per pas (20 ms)

# Initializarea vectorului q = [q0, q1, q2] in unitati normalizate
# Echivalent cu Kp_pwm=0.055, Ki_pwm=0.00075, Kd_pwm=0.17 (compenseaza si asimetria motoarelor)
Q_INIT = np.array([9.03, -15.80, 6.80], dtype=np.float64)
Q_MIN = np.array([3.50, -32.00, 2.00], dtype=np.float64)
Q_MAX = np.array([18.00, -5.00, 14.00], dtype=np.float64)

# Filtru usor pe pozitie si protectie pierdere linie
ALPHA_POS = 0.80
TIMP_MAX_FARA_LINIE = 1.5  # Opreste motoarele daca linia e pierduta > 1.5 secunde


# ==============================================================================
# 2. CLASA REGULATORULUI NEURO-PREDICTIV PID (NP-PID)
# ==============================================================================
class NeuroPredictivePID:
    def __init__(self, cale_model):
        if os.path.isfile(cale_model):
            date = np.load(cale_model)
            get_param = lambda k: date[k]
        else:
            folder = cale_model if os.path.isdir(cale_model) else "."
            get_param = lambda k: np.load(os.path.join(folder, f"{k}.npy"))

        self.W1 = get_param("W1").astype(np.float64)
        self.b1 = get_param("b1").astype(np.float64)
        self.W2 = get_param("W2").astype(np.float64).reshape(-1)
        self.b2 = float(np.squeeze(get_param("b2")))

        self.n_y = int(get_param("N_Y"))
        self.n_u = int(get_param("N_U"))
        self.d = int(get_param("D"))
        self.include_v = bool(get_param("INCLUDE_V_NORM"))
        self.delta_mode = bool(get_param("DELTA_MODE"))
        try:
            self.prag_linie = float(get_param("PRAG_LINIE"))
        except (KeyError, FileNotFoundError):
            self.prag_linie = 0.65

        self.y_hist = deque(maxlen=self.n_y)
        self.u_hist = deque(maxlen=self.d + self.n_u)

        self.q = Q_INIT.copy()
        self.e_hist = deque(maxlen=3)
        self.u_prev = 0.0
        self.pasi_fara_linie = 0

    def reset_stare(self):
        """Goleste istoricul ARMAX la pierderea liniei."""
        self.y_hist.clear()
        self.u_hist.clear()
        self.e_hist.clear()
        self.u_prev = 0.0

    def _forward_si_jacobian_x(self, x_vec):
        z = x_vec @ self.W1 + self.b1
        h = np.tanh(z)
        net_out = float(h @ self.W2 + self.b2)

        dh = (1.0 - h * h) * self.W2
        grad_x = dh @ self.W1.T
        return net_out, grad_x

    def _optimizare_on_line(self, y_k, u_k, ref_norm, v_norm):
        y_pred_hist = list(self.y_hist) + [y_k]
        u_pred_hist = list(self.u_hist) + [u_k]

        dy_du_hist = [0.0] * len(y_pred_hist)
        du_du_hist = [0.0] * len(self.u_hist) + [1.0]

        j_cost = 0.0
        grad_j_u = LAMBDA_DU * (u_k - self.u_prev)

        for _ in range(ORIZONT_PRED):
            y_past = [y_pred_hist[-i] for i in range(1, self.n_y + 1)]
            u_past = [u_pred_hist[-self.d - i] for i in range(self.n_u)]
            intrare = y_past + u_past
            if self.include_v:
                intrare.append(v_norm)

            x_vec = np.array(intrare, dtype=np.float64)
            net_out, grad_x = self._forward_si_jacobian_x(x_vec)
            y_next = (y_pred_hist[-1] + net_out) if self.delta_mode else net_out

            dnet_du = 0.0
            for i in range(self.n_y):
                dnet_du += grad_x[i] * dy_du_hist[-1 - i]
            for i in range(self.n_u):
                dnet_du += grad_x[self.n_y + i] * du_du_hist[-self.d - i]

            dy_next_du = (dy_du_hist[-1] + dnet_du) if self.delta_mode else dnet_du

            err_pred = y_next - ref_norm
            j_cost += 0.5 * (err_pred * err_pred)
            grad_j_u += err_pred * dy_next_du

            y_pred_hist.append(y_next)
            dy_du_hist.append(dy_next_du)
            u_pred_hist.append(u_k)
            du_du_hist.append(1.0)

        j_cost += 0.5 * LAMBDA_DU * ((u_k - self.u_prev) ** 2)

        if ETA_Q > 0.0:
            vec_e = np.array([self.e_hist[2], self.e_hist[1], self.e_hist[0]], dtype=np.float64)
            self.q = self.q - ETA_Q * grad_j_u * vec_e
            self.q = np.clip(self.q, Q_MIN, Q_MAX)

        return j_cost

    def pas_control(self, y_norm, ref_norm, v_norm):
        """
        Returneaza: (u_norm, viteza_baza_efectiva, j_cost, predictie_activa, stop_siguranta)
        """
        # 1. Protectie la pierderea liniei (|y_norm| > 0.65)
        if abs(y_norm) > self.prag_linie:
            self.pasi_fara_linie += 1
            self.reset_stare()

            if self.pasi_fara_linie * TS > TIMP_MAX_FARA_LINIE:
                return 0.0, 0.0, 0.0, False, True

            u_recover = float(np.sign(y_norm) * 0.36)
            return u_recover, 18.0, 0.0, False, False

        self.pasi_fara_linie = 0
        e_k = y_norm - ref_norm

        # La primul pas pe linie, initializam u_prev cu actiunea proportionala Kp * e_k
        # pentru a raspunde imediat fara intarziere si fara soc derivativ
        if len(self.e_hist) == 0:
            self.e_hist.extend([e_k, e_k, e_k])
            kp_init = -self.q[1] - 2.0 * self.q[2]
            self.u_prev = float(np.clip(kp_init * e_k, -v_norm, v_norm))
        else:
            self.e_hist.append(e_k)

        # 2. Legea PID incrementala
        du_k = (
            self.q[0] * self.e_hist[2]
            + self.q[1] * self.e_hist[1]
            + self.q[2] * self.e_hist[0]
        )
        du_k = float(np.clip(du_k, -DU_MAX, DU_MAX))

        u_raw = self.u_prev + du_k
        u_k = float(np.clip(u_raw, -v_norm, v_norm))

        # 3. Optimizarea on-line a parametrilor q daca bufferul ARMAX este complet
        j_cost = 0.0
        predictie_activa = (
            len(self.y_hist) >= self.n_y and len(self.u_hist) >= (self.d + self.n_u)
        )
        if predictie_activa:
            j_cost = self._optimizare_on_line(y_norm, u_k, ref_norm, v_norm)

        # 4. Actualizarea bufferelor pentru pasul urmator
        self.y_hist.append(y_norm)
        self.u_hist.append(u_k)
        self.u_prev = u_k

        return u_k, VITEZA_BAZA, j_cost, predictie_activa, False


# ==============================================================================
# 3. INITIALIZARE ROBOT SI BUCLA PRINCIPALA DE 50 HZ
# ==============================================================================
def citeste_pozitie(tr):
    res = tr.readLine()
    return float(res[0] if isinstance(res, (tuple, list)) else res)


def calibreaza_senzori(Ab, tr):
    print("Calibrare senzori IR... Misca robotul stanga-dreapta peste linie.")
    time.sleep(0.5)
    for _ in range(120):
        tr.calibrate()
        time.sleep(0.01)
    Ab.stop()
    print("Calibrare finalizata! Asaza robotul centrat pe linie si apasa ENTER.")
    input()


def seteaza_motoare(Ab, viteza_baza, regulator):
    """
    Identic cu functia ta PD():
    incetineste roata din interiorul virajului cu setPWMA / setPWMB.
    """
    regulator = max(-viteza_baza, min(viteza_baza, regulator))
    if regulator < 0:
        Ab.setPWMA(viteza_baza + regulator)
        Ab.setPWMB(viteza_baza)
    else:
        Ab.setPWMA(viteza_baza)
        Ab.setPWMB(viteza_baza - regulator)


def main():
    Ab = AlphaBot2()
    tr = TRSensor()
    controller = NeuroPredictivePID(FISIER_MODEL)

    calibreaza_senzori(Ab, tr)

    v_norm = VITEZA_BAZA / PWM_NORM_SCALE
    ref_norm = (REF_POS - POS_CENTER) / POS_CENTER

    pos_filtrata = citeste_pozitie(tr)
    Ab.forward()

    t_start = time.perf_counter()
    t_next = t_start

    with open(FISIER_LOG, "w", newline="", encoding="utf-8") as f_csv:
        writer = csv.writer(f_csv)
        writer.writerow([
            "t", "dt", "position", "ref", "y_norm", "ref_norm",
            "u_norm", "regulator", "v_norm", "q0", "q1", "q2", "J_cost", "pred_activa"
        ])

        print(f"Pornire bucla NP-PID (VITEZA_BAZA={VITEZA_BAZA}, ETA_Q={ETA_Q}). Ctrl+C pentru oprire.")

        try:
            t_prev = t_start
            while True:
                t_now = time.perf_counter()
                dt = t_now - t_prev
                t_prev = t_now
                t_rel = t_now - t_start

                pos_raw = citeste_pozitie(tr)
                pos_filtrata = ALPHA_POS * pos_raw + (1.0 - ALPHA_POS) * pos_filtrata
                y_norm = (pos_filtrata - POS_CENTER) / POS_CENTER

                u_norm, v_baza_ef, j_cost, pred_activa, stop_sig = controller.pas_control(
                    y_norm, ref_norm, v_norm
                )

                if stop_sig:
                    print("\nLinia a fost pierduta peste 1.5s — oprire de siguranta.")
                    break

                regulator = u_norm * PWM_NORM_SCALE
                seteaza_motoare(Ab, v_baza_ef, regulator)

                writer.writerow([
                    round(t_rel, 4), round(dt, 5), round(pos_filtrata, 2), REF_POS,
                    round(y_norm, 5), round(ref_norm, 5), round(u_norm, 5),
                    round(regulator, 2), round(v_norm, 3),
                    round(controller.q[0], 4), round(controller.q[1], 4),
                    round(controller.q[2], 4), round(j_cost, 6), int(pred_activa)
                ])

                t_next += TS
                sleep_time = t_next - time.perf_counter()
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    t_next = time.perf_counter()

        except KeyboardInterrupt:
            print("\nOprire manuala detectata.")
        finally:
            Ab.stop()
            GPIO.cleanup()
            print(f"Motoare oprite. Datele au fost salvate in '{FISIER_LOG}'.")


if __name__ == "__main__":
    main()
