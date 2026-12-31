import asyncio, json, time, sys

# Mock arm bridge on 127.0.0.1:19092 (real RFC6455 WebSocket server via websockets lib)
# Simulates real arm_web_bridge protocol for non-motion protocol verification.

async def handler(ws):
    state = "idle"
    active = False
    ts = time.time()
    finish_at = 0.0
    pending_state = "idle"

    async def ticker():
        nonlocal state, active, ts
        while True:
            await asyncio.sleep(0.15)
            now = time.time()
            if active and now >= finish_at:
                active = False
                state = pending_state
                ts = time.time()
            msg = {
                "xyz": {"X": 250.0, "Y": 0.0, "Z": 40.0},
                "task": {
                    "state": state, "step": "sim", "active": active, "holding": state.startswith("holding"),
                    "ts": ts, "lift_verified": state.startswith("holding"),
                    "msg": "mock bridge state=" + state
                }
            }
            try:
                await ws.send(json.dumps(msg))
            except Exception:
                return

    t = asyncio.create_task(ticker())
    try:
        async for raw in ws:
            s = str(raw).strip()
            if s == "ARM_ON":
                await ws.send(json.dumps({"mode": "arm_state", "enabled": True}))
            elif s.startswith("PICK_AT"):
                if state.startswith("holding"):
                    await ws.send(json.dumps({"mode": "task_ack", "ok": False, "error": "already holding"}))
                else:
                    await ws.send(json.dumps({"mode": "task_ack", "ok": True, "action": "pick_xy"}))
                    active = True
                    ts = time.time()
                    pending_state = "holding_unverified"
                    finish_at = time.time() + 1.5
            elif s.startswith("PLACE_AT"):
                await ws.send(json.dumps({"mode": "task_ack", "ok": True, "action": "place_xy"}))
                active = True
                ts = time.time()
                pending_state = "done"
                finish_at = time.time() + 1.2
            elif s == "PING":
                pass
            elif s == "TASK_ABORT":
                active = False
                state = "aborted"
                ts = time.time()
    except Exception:
        pass
    finally:
        t.cancel()


async def main():
    import websockets
    async with websockets.serve(handler, "127.0.0.1", 19092, ping_interval=None):
        print("MOCK_BRIDGE_READY on 19092", flush=True)
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
