"""Set the overload threshold (EEPROM 0x24, %) of some motors, then show every motor's value read fresh.

    uv run --project norma-core/software/station/examples/elrobot-ik-api python arm/set_overload.py 80 2 3

A motor whose load stays above this many % for the protection time (0x23, 2 s) drops to the protective torque
(0x22, 20%): "overloaded". All 8 came at 25%. Sun 6 Dec 10:55: motors 2 and 3 raised to 80 (the servo's factory
default) because the shoulder overloaded at full reach (user asked). Back: ... set_overload.py 25 2 3.
EEPROM: it stays through power cycles and git checkouts. Run only with the arm idle (nothing moves)."""
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_node as A
from elrobot_ik.station.commands import sync_write
from elrobot_ik.station.proto import st3215_pb2

ADDR_LOCK, ADDR_OVERLOAD = 0x37, 0x24


def show(m) -> None:
    st = st3215_pb2.InferenceState.FromString(m.client.latest_frame)
    for b in st.buses:
        if b.bus.serial_number == A.ARM_ID:
            for mo in sorted(b.motors, key=lambda x: x.id):
                print(f"  m{mo.id}: overload {mo.state[ADDR_OVERLOAD]}% for {mo.state[0x23] * 10} ms")


async def main(value: int, motors: list[int]) -> None:
    m = await A.StationMover.connect("ws://localhost:8889/api", A.ARM_ID)
    await asyncio.sleep(0.5)
    s = m.serial
    await m.client.send_commands([sync_write(s, ADDR_LOCK, [(i, b"\x00") for i in motors])])
    await asyncio.sleep(0.1)
    await m.client.send_commands([sync_write(s, ADDR_OVERLOAD, [(i, bytes([value])) for i in motors])])
    await asyncio.sleep(0.1)
    for i in motors:   # the same value again, deferred (no ACTION is sent): the station's EEPROM copy is cached and
        c = st3215_pb2.Command(target_bus_serial=s)   # only a reg_write makes it read this motor's EEPROM afresh
        c.reg_write.motor_id, c.reg_write.address, c.reg_write.value = i, ADDR_OVERLOAD, bytes([value])
        await m.client.send_commands([c])
        await asyncio.sleep(0.1)
    await m.client.send_commands([sync_write(s, ADDR_LOCK, [(i, b"\x01") for i in motors])])
    await asyncio.sleep(2.0)
    show(m)


if __name__ == "__main__":
    if len(sys.argv) < 3 or not 0 < int(sys.argv[1]) <= 100:
        sys.exit("usage: set_overload.py PERCENT MOTOR [MOTOR ...]")
    asyncio.run(main(int(sys.argv[1]), [int(a) for a in sys.argv[2:]]))
