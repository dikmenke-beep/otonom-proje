import math

from robot_bridge.bridge_logic import (
    twist_to_wheel_speeds,
    limit_wheel_speeds,
    speed_to_voltage,
    format_command,
    parse_reply,
)


def test_straight_and_turn():
    assert twist_to_wheel_speeds(0.3, 0.0, 0.2) == (0.3, 0.3)
    vr, vl = twist_to_wheel_speeds(0.0, 1.0, 0.2)   # sola (CCW) yerinde donus
    assert math.isclose(vr, 0.1) and math.isclose(vl, -0.1)


def test_limit_keeps_ratio():
    vr, vl = limit_wheel_speeds(1.2, 0.6, 0.6)
    assert math.isclose(vr, 0.6) and math.isclose(vl, 0.3)
    assert limit_wheel_speeds(0.2, -0.1, 0.6) == (0.2, -0.1)


def test_speed_to_voltage():
    assert speed_to_voltage(0.0, 0.6, 2.75, 6.0) == 0.0
    assert math.isclose(speed_to_voltage(0.6, 0.6, 2.75, 6.0), 6.0)
    assert math.isclose(speed_to_voltage(-0.3, 0.6, 2.75, 6.0), -(2.75 + 0.5 * 3.25))
    assert math.isclose(speed_to_voltage(5.0, 0.6, 2.75, 6.0), 6.0)       # doyma
    assert 2.75 <= speed_to_voltage(0.01, 0.6, 2.75, 6.0) < 2.9          # olu bolgenin hemen ustu


def test_format_command():
    assert format_command(3.0, 2.5, 6.0) == "3.00,2.50,0,0"
    assert format_command(-3.0, 2.5, 6.0) == "3.00,2.50,1,0"
    assert format_command(9.0, -9.0, 6.0) == "6.00,6.00,0,1"
    assert format_command(0.0, -0.0, 6.0) == "0.00,0.00,0,0"


def test_parse_reply():
    assert parse_reply("OK,103,86,0,1\r") == ("OK", 103, -86)
    assert parse_reply("OK,0,0,0,0") == ("OK", 0, 0)
    assert parse_reply("READY") == ("READY",)
    assert parse_reply("TIMEOUT\r\n") == ("TIMEOUT",)
    assert parse_reply("D,200") == ("D", 200)
    assert parse_reply("OK-69,103") is None          # karakter kaybi
    assert parse_reply("OK,300,0,0,0") is None
    assert parse_reply("garbage") is None


def test_min_drive_v_floor():
    from robot_bridge.bridge_logic import speed_to_voltage
    # kucuk komut taban voltaja yukselir, isaret korunur
    assert abs(speed_to_voltage(0.05, 0.63, 2.13, 6.0, min_drive_v=3.0) - 3.0) < 1e-9
    assert abs(speed_to_voltage(-0.05, 0.63, 2.13, 6.0, min_drive_v=3.0) + 3.0) < 1e-9
    # buyuk komut etkilenmez
    v = speed_to_voltage(0.3, 0.63, 2.13, 6.0, min_drive_v=3.0)
    assert abs(v - (2.13 + 0.3 / 0.63 * (6.0 - 2.13))) < 1e-9
    # sifir komut sifir kalir
    assert speed_to_voltage(0.0, 0.63, 2.13, 6.0, min_drive_v=3.0) == 0.0


def test_apply_kick():
    from robot_bridge.bridge_logic import apply_kick
    # kalkista kucuk voltaj tekme seviyesine cikar, isaret korunur
    assert apply_kick(2.7, 0.1, 3.4, 0.3, 6.0) == 3.4
    assert apply_kick(-2.7, 0.1, 3.4, 0.3, 6.0) == -3.4
    # tekme suresi bitince normal voltaj
    assert apply_kick(2.7, 0.5, 3.4, 0.3, 6.0) == 2.7
    # buyuk voltaj zaten yuksek: degismez; sifir sifir kalir; kapali tekme etkisiz
    assert apply_kick(4.5, 0.0, 3.4, 0.3, 6.0) == 4.5
    assert apply_kick(0.0, 0.0, 3.4, 0.3, 6.0) == 0.0
    assert apply_kick(2.7, 0.0, 0.0, 0.3, 6.0) == 2.7
