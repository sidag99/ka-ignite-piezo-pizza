"""Run: python voice/test_intents.py  (plain asserts, no test framework needed)."""

from intents import has_wake_word, match

CASES = [
    # fetch
    ("Screwdriver, please.", "fetch", "screwdriver"),
    ("Can I have the screwdriver?", "fetch", "screwdriver"),
    ("give me the driver", "fetch", "screwdriver"),
    ("screw driver", "fetch", "screwdriver"),
    ("Cutter, please!", "fetch", "cutter"),
    ("pass me the side cutters", "fetch", "cutter"),
    ("I need the snips", "fetch", "cutter"),
    ("the Knipex please", "fetch", "cutter"),
    ("Cut out, please.", "fetch", "cutter"),      # heard in the first mic test
    ("cut her please", "fetch", "cutter"),
    ("pliers", "fetch", "tool3"),
    ("hand me the needle-nose", "fetch", "tool3"),
    # tidy
    ("Tidy up.", "tidy", None),
    ("put it back", "tidy", None),
    ("put the cutter back please", "tidy", None),
    ("clean up the bench", "tidy", None),
    # stop wins over everything
    ("Stop!", "stop", None),
    ("wait", "stop", None),
    ("stop, not the cutter", "stop", None),
    ("hold on", "stop", None),
    # resume, home
    ("go on", "resume", None),
    ("OK, continue.", "resume", None),
    ("resume", "resume", None),
    ("go home", "home", None),
    # dance (A15); "stop dancing" still stops
    ("Let's dance.", "dance", None),
    ("can you do a dance for us", "dance", None),
    ("stop dancing", "stop", None),
    # stop box menu moves by voice
    ("Go upright.", "upright", None),
    ("Upright.", "upright", None),
    ("stand up", "upright", None),
    ("open the jaws", "jaw_open", None),
    ("Open.", "jaw_open", None),
    ("let go", "jaw_open", None),
    ("close the jaws", "jaw_close", None),
    ("Close.", "jaw_close", None),
    ("spin the wrist", "wrist_spin", None),
    ("stop, close the jaws", "stop", None),
    # the newer tools
    ("pencil please", "fetch", "pencil"),
    ("can I have the lip balm", "fetch", "lip_balm"),
    ("forceps", "fetch", "forceps"),
    ("pass me the tweezers", "fetch", "forceps"),
    ("grab the cutter", "fetch", "cutter"),
    ("get me the screwdriver, it is close", "jaw_close", None),  # known: move words win over tools
]

NO_MATCH = ["", "what", "cut it out", "hello robot", "give me a screw", "the cutter and the screwdriver",
            "thank you", "nice"]


def test():
    for text, intent, tool in CASES:
        got = match(text)
        assert got == {"intent": intent, "tool": tool}, f"{text!r}: got {got}"
    for text in NO_MATCH:
        assert match(text) is None, f"{text!r}: got {match(text)}"
    assert has_wake_word("Robot, cutter please.") and has_wake_word("hey robot, tidy up")
    assert not has_wake_word("pass me the cutter") and not has_wake_word("robotic arm")
    assert match("Robot, cutter please.") == {"intent": "fetch", "tool": "cutter"}
    print(f"ok: {len(CASES)} phrasings matched, {len(NO_MATCH)} rejected, wake word")


if __name__ == "__main__":
    test()
