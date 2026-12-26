"""ROS'tan bagimsiz saf hesap fonksiyonlari (test edilebilsin diye ayri dosyada).

Isaret kurali: pozitif = ileri, negatif = geri. Sag once, sol sonra.
Arduino protokolu: "SagV,SolV,SwSag,SwSol"  (voltajlar >= 0, Sw: 0 ileri / 1 geri)
"""

import math


def twist_to_wheel_speeds(v, w, track_width):
    """Diferansiyel surus: lineer v [m/s], acisal w [rad/s] -> (sag, sol) teker hizi [m/s].

    Skid-steer (4 teker) icin track_width 'etkin' aciklıktir; geometrik degerden buyuk cikabilir,
    deneyle ayarlanmali.
    """
    v_right = v + w * track_width / 2.0
    v_left = v - w * track_width / 2.0
    return v_right, v_left


def limit_wheel_speeds(v_right, v_left, max_speed):
    """Iki tekerden biri sinira tasarsa ikisini ayni oranda kucult (donus egriligi korunur)."""
    peak = max(abs(v_right), abs(v_left))
    if peak > max_speed > 0.0:
        k = max_speed / peak
        return v_right * k, v_left * k
    return v_right, v_left


def speed_to_voltage(speed, max_wheel_speed, deadband_v, v_max, min_speed=1e-3, min_drive_v=0.0):
    """Acik cevrim, yaklasik esleme: teker hizi [m/s] -> isaretli voltaj [V].

    0 hiz -> 0 V. Sifir olmayan hiz -> olu bolge ustunden dogrusal:
        |V| = deadband_v + (|speed| / max_wheel_speed) * (v_max - deadband_v)
    min_drive_v > 0 ise sifir olmayan her komut en az bu voltaji alir (durgun surtunme:
    robot duruyorken bu voltajin altinda harekete baslamaz).
    Bu bir hiz KONTROLU degildir; gercek hiz komuta esit varsayilmaz.
    """
    if abs(speed) < min_speed or max_wheel_speed <= 0.0:
        return 0.0
    frac = min(abs(speed) / max_wheel_speed, 1.0)
    mag = deadband_v + frac * (v_max - deadband_v)
    mag = min(max(mag, min_drive_v), v_max)
    return math.copysign(mag, speed)


def apply_kick(voltage, elapsed, kick_v, kick_time, v_max):
    """Kalkis tekmesi: teker duruyorken harekete baslatildiginda ilk kick_time saniye
    boyunca en az kick_v uygula (durgun surtunmeyi yenmek icin), sonra normal voltaja don.

    voltage: isaretli hedef voltaj; elapsed: bu yondeki hareketin baslamasindan beri gecen sure.
    """
    if voltage == 0.0 or kick_v <= 0.0 or elapsed >= kick_time:
        return voltage
    mag = min(max(abs(voltage), kick_v), v_max)
    return math.copysign(mag, voltage)


def clamp_voltage(v, v_max):
    return max(-v_max, min(v_max, v))


def format_command(v_right, v_left, v_max):
    """Isaretli sag/sol voltaji Arduino satirina cevir (sonunda '\\n' yok)."""
    vr = clamp_voltage(v_right, v_max)
    vl = clamp_voltage(v_left, v_max)
    sw_r = 1 if vr < 0 else 0
    sw_l = 1 if vl < 0 else 0
    return f"{abs(vr):.2f},{abs(vl):.2f},{sw_r},{sw_l}"


def parse_reply(line):
    """Arduino cevabini ayristir.

    Donus: ('OK', pwm_sag_isaretli, pwm_sol_isaretli) | ('READY',) | ('TIMEOUT',) | ('ERR',)
           | ('D', ms) | None (taninmayan/bozuk satir)
    """
    line = line.strip()
    if line in ("READY", "TIMEOUT", "ERR"):
        return (line,)
    parts = line.split(",")
    if parts[0] == "OK" and len(parts) == 5:
        try:
            pr, pl, sr, sl = (int(p) for p in parts[1:])
        except ValueError:
            return None
        if not (0 <= pr <= 255 and 0 <= pl <= 255 and sr in (0, 1) and sl in (0, 1)):
            return None
        return ("OK", -pr if sr else pr, -pl if sl else pl)
    if parts[0] == "D" and len(parts) == 2:
        try:
            return ("D", int(parts[1]))
        except ValueError:
            return None
    return None
