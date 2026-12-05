"""Run: python voice/test_intents.py  (plain asserts, no test framework needed)."""

from intents import match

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
]

NO_MATCH = ["", "what", "cut it out", "hello robot", "give me a screw", "the cutter and the screwdriver",
            "thank you", "nice"]


def test():
    for text, intent, tool in CASES:
        got = match(text)
        assert got == {"intent": intent, "tool": tool}, f"{text!r}: got {got}"
    for text in NO_MATCH:
        assert match(text) is None, f"{text!r}: got {match(text)}"
    print(f"ok: {len(CASES)} phrasings matched, {len(NO_MATCH)} rejected")


if __name__ == "__main__":
    test()
