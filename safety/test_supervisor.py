"""Tests for supervisor.py (no broker): uvx --with paho-mqtt pytest safety/"""
import json

from supervisor import DisplayThrottle, Supervisor


def send(sup, topic, now, **payload):
    sup.on_message(topic, json.dumps(payload).encode(), now)


def box(sup, now, pressed=False):
    send(sup, "safety/estop", now, pressed=pressed, ts=1)


def hand(sup, now, present=False, zone=None):
    send(sup, "vision/hand", now, present=present, zone=zone, ts=1)


def healthy(use_vision=True, now=0.0):
    sup = Supervisor(use_vision=use_vision)
    box(sup, now)
    hand(sup, now)
    return sup


# ---- stop box ----
def test_stop_before_any_message():
    assert Supervisor().decide(0.0) == ("STOP", "heartbeat_lost")
    assert Supervisor(use_vision=False).decide(0.0) == ("STOP", "heartbeat_lost")


def test_run_when_box_released_and_no_hand():
    assert healthy().decide(0.1) == ("RUN", None)


def test_stop_when_pressed_and_run_after_resume():
    sup = healthy()
    box(sup, 0.1, pressed=True)
    assert sup.decide(0.1) == ("STOP", "estop")
    box(sup, 0.2, pressed=False)
    hand(sup, 0.2)
    assert sup.decide(0.2) == ("RUN", None)


def test_stop_when_box_goes_quiet():
    sup = healthy(use_vision=False)
    assert sup.decide(0.49)[0] == "RUN"
    assert sup.decide(0.5) == ("STOP", "heartbeat_lost")


def test_box_recovers_when_heartbeat_returns():
    sup = healthy(use_vision=False)
    assert sup.decide(2.0)[0] == "STOP"
    box(sup, 2.0)
    assert sup.decide(2.0) == ("RUN", None)


def test_broken_estop_message_counts_as_pressed():
    sup = healthy(use_vision=False)
    sup.on_message("safety/estop", b"not json", 0.1)
    assert sup.decide(0.1) == ("STOP", "estop")
    send(sup, "safety/estop", 0.2, ts=1)  # no "pressed"
    assert sup.decide(0.2) == ("STOP", "estop")


def test_box_clock_is_ignored():
    # The box's ts may be wrong (no internet for its clock): only arrival time counts.
    sup = Supervisor(use_vision=False)
    send(sup, "safety/estop", 10.0, pressed=False, ts=0)
    assert sup.decide(10.1) == ("RUN", None)


# ---- vision ----
def test_stop_when_vision_goes_quiet():
    sup = healthy()
    box(sup, 0.6)
    assert sup.decide(0.6) == ("STOP", "heartbeat_lost")


def test_no_vision_mode_ignores_hand():
    sup = Supervisor(use_vision=False)
    box(sup, 0.0)
    hand(sup, 0.0, present=True, zone="work")
    assert sup.decide(0.1) == ("RUN", None)


def test_stop_for_hand_in_work_zone():
    sup = healthy()
    hand(sup, 0.1, present=True, zone="work")
    assert sup.decide(0.1) == ("STOP", "hand_in_work_zone")
    hand(sup, 0.2, present=False)
    assert sup.decide(0.2) == ("RUN", None)


def test_hand_at_handover_spot_is_fine():
    sup = healthy()
    hand(sup, 0.1, present=True, zone="handover")
    assert sup.decide(0.1) == ("RUN", None)


def test_hand_in_work_zone_allowed_during_handover_only():
    sup = healthy()
    send(sup, "arm/status", 0.1, busy=True, action="go_handover", result=None)
    hand(sup, 0.1, present=True, zone="work")
    assert sup.decide(0.1) == ("RUN", None)
    send(sup, "arm/status", 0.2, busy=True, action="home", result=None)
    assert sup.decide(0.2) == ("STOP", "hand_in_work_zone")


def test_unknown_or_broken_hand_counts_as_work_zone():
    sup = healthy()
    hand(sup, 0.1, present=True, zone=None)
    assert sup.decide(0.1) == ("STOP", "hand_in_work_zone")
    sup.on_message("vision/hand", b"{}", 0.2)
    assert sup.decide(0.2) == ("STOP", "hand_in_work_zone")


def test_estop_wins_over_everything():
    sup = healthy()
    box(sup, 0.1, pressed=True)
    hand(sup, 0.1, present=True, zone="work")
    assert sup.decide(0.1) == ("STOP", "estop")


# ---- safety/display (screens only) ----
def test_display_sent_on_change_else_once_a_second():
    d = DisplayThrottle(every_s=1.0)
    assert d.due(("RUN", None, False), 0.0)
    assert not d.due(("RUN", None, False), 0.5)
    assert d.due(("STOP", "estop", False), 0.6)          # change: at once
    assert not d.due(("STOP", "estop", False), 1.5)
    assert d.due(("STOP", "estop", False), 1.6)          # unchanged: once a second


def test_arm_busy_for_display():
    sup = Supervisor(use_vision=False)
    assert not sup.arm_busy_now(0.0)
    send(sup, "arm/status", 0.0, busy=True, action="home", result=None)
    assert sup.arm_busy_now(0.5)
    assert not sup.arm_busy_now(1.5)                     # arm/status gone quiet: not shown as busy
    send(sup, "arm/status", 2.0, busy=False, action="home", result="ok")
    assert not sup.arm_busy_now(2.1)


# ---- safety/estop arriving twice (USB bridge + Wi-Fi) ----
def test_late_wifi_copy_cannot_undo_a_press():
    sup = Supervisor(use_vision=False)
    send(sup, "safety/estop", 0.0, pressed=False, boot=7, seq=10)
    send(sup, "safety/estop", 0.1, pressed=True, boot=7, seq=11)       # USB: pressed
    send(sup, "safety/estop", 0.15, pressed=False, boot=7, seq=10)     # Wi-Fi, late: older message
    assert sup.decide(0.2) == ("STOP", "estop")


def test_duplicate_does_not_refresh_the_heartbeat():
    sup = Supervisor(use_vision=False)
    send(sup, "safety/estop", 0.0, pressed=False, boot=7, seq=5)
    send(sup, "safety/estop", 0.45, pressed=False, boot=7, seq=5)      # the same message again, late
    assert sup.decide(0.6) == ("STOP", "heartbeat_lost")


def test_box_restart_resets_seq():
    sup = Supervisor(use_vision=False)
    send(sup, "safety/estop", 0.0, pressed=True, boot=7, seq=300)
    send(sup, "safety/estop", 0.1, pressed=False, boot=8, seq=1)   # restarted box: new boot id
    assert sup.decide(0.2) == ("RUN", None)


def test_estop_without_seq_still_works():
    sup = Supervisor(use_vision=False)
    send(sup, "safety/estop", 0.0, pressed=False)
    assert sup.decide(0.1) == ("RUN", None)


# ---- usb_bridge.py line parsing ----
def test_bridge_parses_heartbeat_lines():
    from usb_bridge import parse
    m = parse("HB 123 45 1\r")
    assert m["pressed"] is True and m["boot"] == 123 and m["seq"] == 45
    assert parse("HB 123 46 0")["pressed"] is False
    for junk in ("button: STOP", "HB 1 2", "HB a b c", "HB 1 2 7", ""):
        assert parse(junk) is None
