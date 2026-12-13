import time
import csv
import RPi.GPIO as GPIO
from AlphaBot2 import AlphaBot2
from TRSensors import TRSensor

# ---------------- Parametri identici cu scriptul tau ----------------
thresh = 300
pivot_speed = 18
slow_speed = 12
min_turn_time = 0.15
advance_time = 0.03

# ---------------- Parametri ajustati pentru achizitie curata ----------------
Kp = 0.05               # <--- MODIFICAT (evita saturatia comenzii)
Kd = 0.15               # <--- MODIFICAT
pos_ant = 2000.0        # <--- MODIFICAT (retine pozitia anterioara, nu eroarea)

T = 0.020               # Perioada fixa de esantionare: 20 ms (50 Hz)
U_NORM_MAX = 50.0       # Factor fix de normalizare pentru comanda u
V_NORM_MAX = 50.0       # Factor fix de normalizare pentru viteza de baza
PRBS_AMP = 25.0         # <--- MODIFICAT (amplitudine PRBS mai blanda)

# <--- MODIFICAT: Profil extins (~36 secunde -> ~1800 esantioane) cu trepte moderate
EXPERIMENT_SCHEDULE = [
    (3.0,    0.0, 35.0),
    (3.0,  140.0, 35.0),
    (3.0, -140.0, 35.0),
    (3.0,    0.0, 28.0),
    (3.0,  160.0, 28.0),
    (3.0, -160.0, 28.0),
    (3.0,    0.0, 45.0),
    (3.0,  120.0, 45.0),
    (3.0, -120.0, 45.0),
    (3.0,  150.0, 35.0),
    (3.0, -150.0, 35.0),
    (3.0,    0.0, 35.0),
]

Ab = AlphaBot2()
Tr = TRSensor()


class LFSR_PRBS:
    """Generator binar pseudo-aleator (registru de deplasare pe 7 biti)."""
    def __init__(self, seed=0x7F):
        self.state = seed

    def next_bit(self):
        bit = ((self.state >> 6) ^ (self.state >> 5)) & 1
        self.state = ((self.state << 1) | bit) & 0x7F
        return 1.0 if bit else -1.0


def calibrare():
    for i in range(0, 100):
        if i < 25 or i >= 75:
            Ab.right()
        else:
            Ab.left()
        Ab.setPWMA(30)
        Ab.setPWMB(30)
        Tr.calibrate()

    Ab.stop()
    print("Calibrated Min:", Tr.calibratedMin)
    print("Calibrated Max:", Tr.calibratedMax)


def normalization(vect, thresh):
    return [0 if v <= thresh else 1 for v in vect]


def turn(direction, timeout=3):
    global pos_ant

    Ab.setPWMA(pivot_speed)
    Ab.setPWMB(pivot_speed)
    if direction == "left":
        Ab.left()
    else:
        Ab.right()

    start = time.time()
    slowed = False
    while time.time() - start < timeout:
        elapsed = time.time() - start
        if elapsed > min_turn_time and not slowed:
            Ab.setPWMA(slow_speed)
            Ab.setPWMB(slow_speed)
            slowed = True

        _, raw = Tr.readLine()
        s = normalization(raw, thresh)
        if elapsed > min_turn_time and (s[1] == 1 or s[2] == 1 or s[3] == 1):
            break
        time.sleep(0.003)

    Ab.stop()
    time.sleep(0.05)
    Ab.forward()
    pos_ant = 2000.0    # <--- MODIFICAT (resetare pozitie anterioara)


def PD(position, ref, viteza_baza):
    global pos_ant

    eroare = position - ref
    d_pos = position - pos_ant      # <--- MODIFICAT (derivata pe pozitia masurata)
    pos_ant = position

    regulator_raw = Kp * eroare + Kd * d_pos
    regulator = max(-viteza_baza, min(viteza_baza, regulator_raw))

    if regulator < 0:
        Ab.setPWMA(viteza_baza + regulator)
        Ab.setPWMB(viteza_baza)
    else:
        Ab.setPWMA(viteza_baza)
        Ab.setPWMB(viteza_baza - regulator)

    return eroare, regulator_raw, regulator


def colectare(nume_fisier="date_identificare_curate.csv"):
    Ab.stop()
    print("Pregatire colectare date NNARMAX...")
    time.sleep(0.3)

    calibrare()
    print("Aseaza robotul centrat pe linie! Pornire in 3 secunde...")
    time.sleep(3.0)     # <--- MODIFICAT (timp pentru aliniere pe linie)
    Ab.forward()

    prbs = LFSR_PRBS()
    orientation = "straight"
    segment_id = 0
    log_data = []

    start_time = time.perf_counter()
    next_tick = start_time
    prev_tick = start_time

    try:
        for duration, step_offset, viteza_baza in EXPERIMENT_SCHEDULE:
            phase_end = time.perf_counter() + duration
            prbs_counter = 0
            prbs_val = 0.0

            while time.perf_counter() < phase_end:
                now = time.perf_counter()
                if now < next_tick:
                    time.sleep(next_tick - now)
                now = time.perf_counter()
                dt_actual = now - prev_tick
                prev_tick = now
                next_tick += T

                if prbs_counter % 3 == 0:
                    prbs_val = prbs.next_bit() * PRBS_AMP
                prbs_counter += 1

                position, raw = Tr.readLine()
                Sensors = normalization(raw, thresh)

                if Sensors[0] == 1 and Sensors[4] == 0:
                    orientation = "left"
                elif Sensors[4] == 1 and Sensors[0] == 0:
                    orientation = "right"
                elif Sensors[2] == 1 and Sensors[0] == 0 and Sensors[4] == 0:
                    orientation = "straight"

                if sum(Sensors) == 0 and orientation != "straight":
                    Ab.setPWMA(viteza_baza)
                    Ab.setPWMB(viteza_baza)
                    time.sleep(advance_time)
                    Ab.stop()
                    time.sleep(0.05)
                    turn(orientation)
                    orientation = "straight"
                    segment_id += 1
                    next_tick = time.perf_counter() + T
                    prev_tick = time.perf_counter()
                    continue

                ref = 2000.0 + step_offset + prbs_val
                eroare, u_raw, u_clipped = PD(position, ref, viteza_baza)

                y_norm = (position - 2000.0) / 2000.0
                u_norm = u_clipped / U_NORM_MAX
                v_norm = viteza_baza / V_NORM_MAX

                log_data.append([
                    round(now - start_time, 4),
                    round(dt_actual, 5),
                    segment_id,
                    position,
                    round(ref, 2),
                    round(eroare, 2),
                    round(u_raw, 2),
                    round(u_clipped, 2),
                    viteza_baza,
                    round(y_norm, 5),
                    round(u_norm, 5),
                    round(v_norm, 5),
                ])

    finally:
        Ab.stop()
        with open(nume_fisier, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t", "dt", "segment_id", "position", "ref", "eroare",
                "u_raw", "u_clipped", "viteza_baza", "y_norm", "u_norm", "v_norm"
            ])
            writer.writerows(log_data)
        print(f"Salvate {len(log_data)} esantioane in '{nume_fisier}'.")


if __name__ == '__main__':
    try:
        colectare("date_identificare_curate.csv")
    except KeyboardInterrupt:
        pass
    finally:
        Ab.stop()
        GPIO.cleanup()
