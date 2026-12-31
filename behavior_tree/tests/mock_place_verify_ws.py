#!/usr/bin/env python3
"""Mock WS bridge on 127.0.0.1:19094 ONLY (never touches real 9092 or serial).
Selects scenario by u in PLACE_AT u v:
  u=101 -> place_verified=false (drop message)
  u=102 -> place_verified=true
  u=103 -> place_verified=null
  u=104 -> omit place_verified key entirely (legacy bridge)
"""
import asyncio, json, time
import websockets

PV_MAP = {101: False, 102: True, 103: None}


async def handle(ws):
    try:
        async for raw in ws:
            s = str(raw).strip()
            if s == "PING":
                continue
            if s == "ARM_ON":
                await ws.send(json.dumps({"mode": "arm_state", "enabled": True}))
                continue
            if s == "TASK_ABORT":
                await ws.send(json.dumps({"mode": "task_ack", "ok": True, "action": "abort"}))
                continue
            if s.startswith("PLACE_AT"):
                parts = s.split()
                u = int(float(parts[1])) if len(parts) >= 2 else 102
                await ws.send(json.dumps({"mode": "task_ack", "ok": True, "action": "place"}))
                t0 = time.time()
                await ws.send(json.dumps({"mode": "telemetry", "task": {"active": True, "state": "placing", "holding": True, "ts": t0, "msg": "running"}}))
                await asyncio.sleep(0.25)
                t = {"active": False, "state": "done", "holding": False, "ts": time.time(),
                     "msg": ("放置完成！深度复检已确认物块到位（耗时 6.2 秒）" if u != 101 else "放置动作已完成，但深度复检未在目标位置检测到物块（可能高速搬运途中滑落）！（耗时 6.3 秒）")}
                if u != 104:
                    t["place_verified"] = PV_MAP.get(u, True)
                await ws.send(json.dumps({"mode": "telemetry", "task": t}))
    except Exception:
        pass


async def main():
    async with websockets.serve(handle, "127.0.0.1", 19094, max_size=1024 * 1024):
        print("MOCK_PV_READY 19094", flush=True)
        await asyncio.Future()


asyncio.run(main())
