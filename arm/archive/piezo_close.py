"""ARCHIVED Sun 6 Dec (branch delicate-grip, KD): the piezo stop-on-contact close for delicate tools and its
gentle squeeze (DELICATE_SQUEEZE, _contact_holds, _close_delicate). Not imported by anything.

Why: delicate tools now close under a very low motor 8 torque cap (DELICATE_TORQUE, 1% by default, per tool
"torque_pct" in gripper/limits.json), so the force itself is the limit. USE_PIEZO had been False since
06:40 anyway (the pad fired on nothing on a pencil). Same branch: delicate picks also skip GRIP_RELIEVE (the
ease-off after a stall) and the SQUEEZE_TEST after the lift.

To bring it back: put these constants, the ArmNode state and methods back in arm/arm_node.py, the piezo
branch at the top of the attempt loop in ArmNode._close, the "gripper/piezo" handling in on_message and the
subscription in main(), and move piezo_tests.py back to arm/test_piezo.py.
Below: verbatim from arm/arm_node.py at d36d430.
"""

# ---- constants ----
# Piezo pad in the fixed jaw (B, gripper/piezo): delicate tools stop closing on contact.
PIEZO_MAX_AGE_S = 1.0        # no gripper/piezo for this long = piezo Pico off: close as before
USE_PIEZO = False            # Sun 6 Dec 06:40, the user: ignore the piezo for now (it fired on nothing on a pencil):
                             # delicate tools close until the jaws stall like the rest. True = stop on contact again
PIEZO_IGNORE_S = 0.15        # contact this soon after the close starts = the jaw's own start jerk
DELICATE_CLOSE_FACTOR = 0.4  # delicate tools close at 40 % speed: less overshoot after the contact
DELICATE_SQUEEZE = 0.02      # after contact, close this much more (0-1 open), just enough to hold

# ---- ArmNode.__init__ ----
#                  use_piezo: bool = USE_PIEZO):
#        self.use_piezo = use_piezo
#        self.piezo_seen_at: float | None = None
#        self.piezo_contact_at: float | None = None

# ---- ArmNode.on_message ----
#        elif topic == "gripper/piezo" and isinstance(msg, dict):
#            now = self.clock()
#            self.piezo_seen_at = now
#            if msg.get("contact") or msg.get("touch") or msg.get("press"):
#                self.piezo_contact_at = now


class ArchivedArmNodeMethods:
    def piezo_alive(self) -> bool:
        return self.piezo_seen_at is not None and self.clock() - self.piezo_seen_at < PIEZO_MAX_AGE_S

    # ---- the piezo branch at the top of the attempt loop in ArmNode._close ----
    async def _close_piezo_branch(self, slow_asked):   # was inline: for attempt in (1, 2): if ...: ... else: <capped close>
        if self.delicate and self.use_piezo and self.piezo_alive():
            status = None
            for _ in range(2):
                status = await self._close_delicate(slow_asked)
                opening = self.mover.gripper_fraction()
                if status != "contact" or opening < GRIP_EMPTY_BELOW:
                    break
                if await self._contact_holds(opening, slow_asked):
                    # the pad felt it and the jaws stop on it: hold it just firmly enough, no stall
                    print(f"  gripped gently on piezo contact (jaws at {opening:.2f})", flush=True)
                    self.hold_ref = await self._fresh_near(self.clock())
                    return
                # Sun 6 Dec 06:35: contact with the jaws at 0.75 on a pencil (~0.3): the pad fired on
                # nothing, the pick lifted empty jaws
                print(f"  piezo contact at {opening:.2f} but the jaws close freely past it: not the tool,"
                      " closing on", flush=True)
                status = None
            if status is None:   # the pad keeps firing on nothing: close until the jaws stall on the tool
                status = await self._drive({8: self.mover.gripper_angle(GRIP_CLOSE_TARGET)}, slow_asked,
                                           DELICATE_CLOSE_FACTOR)
        return status

    async def _contact_holds(self, opening: float, slow_asked: bool) -> bool:
        """After a piezo contact, before lifting: ask the jaws SQUEEZE_TEST tighter. A tool stops them at once;
        closing freely past SQUEEZE_FREE = the pad fired on nothing. Held: settle just DELICATE_SQUEEZE in."""
        await self._drive({8: self.mover.gripper_angle(max(opening - SQUEEZE_TEST, GRIP_SHUT))},
                          slow_asked, DELICATE_CLOSE_FACTOR)
        if opening - self.mover.gripper_fraction() >= SQUEEZE_FREE:
            return False
        await self._drive({8: self.mover.gripper_angle(max(opening - DELICATE_SQUEEZE, GRIP_SHUT))},
                          slow_asked, DELICATE_CLOSE_FACTOR)
        return True

    async def _close_delicate(self, slow_asked: bool) -> str:
        """Close slowly; "contact" as soon as the piezo pad feels the tool (not in the first PIEZO_IGNORE_S)."""
        started = self.clock()
        touched = lambda: (self.piezo_contact_at is not None
                           and self.piezo_contact_at > started + PIEZO_IGNORE_S)
        return await self._drive({8: self.mover.gripper_angle(GRIP_CLOSE_TARGET)}, slow_asked,
                                 DELICATE_CLOSE_FACTOR, stop_when=touched)
