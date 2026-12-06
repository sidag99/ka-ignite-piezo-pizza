"""Words heard -> a fixed command. Plain code, no AI deciding (task D5).

match("cutter, please") -> {"intent": "fetch", "tool": "cutter"}
match("what?")          -> None   (caller says "Sorry, which tool?")

Edit the word lists below after the noise test (D9). Phrases are matched as whole
words, case and punctuation ignored.
"""

import re

# Checked in this order; the first action that matches wins. Stop comes first so
# any sentence with "stop" in it stops, whatever else it says.
ACTION_WORDS = {
    "stop": ["stop", "wait", "hold on", "hold it", "halt", "freeze", "emergency"],
    "resume": ["resume", "continue", "go on", "carry on", "keep going", "go ahead"],
    "home": ["go home", "home position", "back home"],
    "tidy": ["tidy", "tidy up", "clean up", "put it back", "put them back",
             "put back", "put away", "put it away", "tide up"],
    "dance": ["dance", "dancing", "boogie", "show us a dance", "do a dance"],
    # stop box menu moves, by voice too (common/topics.md voice/intent)
    "upright": ["upright", "up right", "stand up", "straight up", "stand tall", "go up"],
    "jaw_open": ["open", "open the jaws", "open jaws", "open jaw", "open the gripper", "open gripper",
                 "release", "let go", "drop it"],
    "jaw_close": ["close", "close the jaws", "close jaws", "close jaw", "close the gripper", "close gripper",
                  "clothes"],
    "wrist_spin": ["spin", "spin the wrist", "spin wrist", "turn the wrist", "turn wrist", "rotate the wrist",
                   "rotate wrist", "twist", "wrist"],
}

# "put the cutter back" is tidy, not a fetch of the cutter.
TIDY_PATTERN = re.compile(r"\bput\b.*\b(back|away)\b")

TOOL_WORDS = {
    "screwdriver": ["screwdriver", "screwdrivers", "screw driver", "driver"],
    "cutter": ["cutter", "cutters", "side cutter", "side cutters", "flush cutter",
               "snips", "snip", "nippers", "knipex", "clippers",
               # common mishearings of "cutter"
               "cut out", "cut her", "cuter", "cutters please", "kutter", "cotter", "cuttor"],
    "tool3": ["pliers", "plier", "player", "players", "needle nose", "needlenose", "tool three", "tool 3"],
    "pencil": ["pencil", "pencils", "pensil", "pen", "pens", "biro", "ballpoint"],
    "lip_balm": ["lip balm", "lipbalm", "lip bomb", "lip bam", "lip balms", "chapstick", "chap stick", "lip salve"],
    "forceps": ["forceps", "forcep", "force ups", "forsaps", "tweezers", "tweezer"],
    "clay_ball": ["clay ball", "clay", "ball", "green ball", "play doh", "playdoh", "clay bowl", "claybal"],
}


# Always-listening mode (voice_server.py, ?wake=1): a sentence counts only if it also says one of these,
# so people talking near the bench ("pass me the cutter") don't move the arm. "stop" needs no wake word.
WAKE_WORDS = ["robot", "robots", "robo", "robert", "hey robot"]


def has_wake_word(text):
    return _has(normalize(text or ""), WAKE_WORDS)


def normalize(text):
    """Lower case, punctuation to spaces, single spaces, padded for whole-word search."""
    words = re.sub(r"[^a-z0-9]+", " ", text.lower()).split()
    return " " + " ".join(words) + " "


def _has(padded, phrases):
    return any(f" {p} " in padded for p in phrases)


def match(text):
    """Return {"intent", "tool"} or None when nothing (or more than one tool) matches."""
    if not text:
        return None
    padded = normalize(text)
    for intent, phrases in ACTION_WORDS.items():
        if _has(padded, phrases) or (intent == "tidy" and TIDY_PATTERN.search(padded)):
            return {"intent": intent, "tool": None}
    tools = [tool for tool, phrases in TOOL_WORDS.items() if _has(padded, phrases)]
    if len(tools) == 1:
        return {"intent": "fetch", "tool": tools[0]}
    return None  # no tool, or two tools named: ask again rather than guess


if __name__ == "__main__":
    import sys
    for line in sys.argv[1:] or sys.stdin:
        print(f"{line.strip()!r:40} -> {match(line)}")
