"""Kalibrasyon hesaplari (ROS'suz, test edilebilir saf fonksiyonlar)."""
import math


def unwrap_total_yaw(yaws):
    """Ardisik yaw degerlerinden (rad, -pi..pi) toplam donus acisi (isaretli)."""
    total = 0.0
    for a, b in zip(yaws, yaws[1:]):
        d = b - a
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        total += d
    return total


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def mean_steady(samples, t_start, t_end, skip=1.0):
    """(t, deger) orneklerinden, ilk `skip` saniye (hizlanma) atlanarak ortalama."""
    values = [v for t, v in samples if t_start + skip <= t <= t_end]
    return sum(values) / len(values) if values else float('nan')


def new_max_wheel_speed(old, commanded, measured):
    """Duz surus: robot komuttan yavas gidiyorsa kopru max_wheel_speed'i kucultulmeli.

    Kopru |V| = olu_bolge + (|v|/max_wheel_speed)*(v_max - olu_bolge) kullanir; gercek hiz
    (V - olu_bolge) ile yaklasik dogrusal oldugundan: yeni = eski * olculen / komut.
    """
    if commanded <= 0 or measured <= 0:
        return float('nan')
    return old * measured / commanded


def new_track_width(old, commanded_w, measured_w):
    """Yerinde donus: robot komuttan yavas donuyorsa (kayma) etkin teker acikligi buyutulmeli.

    Kopru teker hizi = w * track / 2 kullanir. Olculen w kucukse: yeni = eski * komut / olculen.
    (Once duz surus kalibrasyonu yapilmis olmali.)
    """
    if abs(measured_w) < 1e-6:
        return float('nan')
    return old * abs(commanded_w) / abs(measured_w)
