#!/usr/bin/env python3
"""Mock bridge for BT v2 protocol tests (port 19093):
- Replies to ARM_ON with arm_state.
- Rejects PICK_AT_XY with task_ack ok=false (simulating bridge preflight refusal like floor guard / out-of-reach).
- For PICK_AT u v: replies task_ack ok=true, then IMMEDIATELY floods stale pre-task telemetry frames with
  task={state:'idle', active:false, ts: now-0.05} (inside old -0.5s bug window!) to trap buggy clients.
  Then at +0.6s sends active=true state='running' telemetry, and at +1.2s sends active=false state='holding_unverified' lift_verified=false.
"""
import asyncio
import json
import time
import websockets


async def handle(ws):
    task = {"state": "idle", "step": "idle", "active": False, "ts": time.time() - 1.0, "lift_verified": False, "msg": "ready"}

    async def send_tel(ts_val, active, state, lv, msg):
        t = dict(task)
        t.update({"ts": ts_val, "active": active, "state": state, "lift_verified": lv, "msg": msg})
        await ws.send(json.dumps({"mode": "telemetry", "task": t}))

    try:
        async for raw in ws:
            s = str(raw).strip()
            if s == "PING":
                continue
            if s == "ARM_ON":
                await ws.send(json.dumps({"mode": "arm_state", "enabled": True}))
                continue
            if s.startswith("PICK_AT_XY"):
                await ws.send(json.dumps({"mode": "task_ack", "ok": False, "error": "模拟预检拒绝：地面误点/目标不可达"}))
                continue
            if s.startswith("PICK_AT") or s.startswith("PLACE_AT"):
                is_pick = s.startswith("PICK_AT")
                # ack first
                await ws.send(json.dumps({"mode": "task_ack", "ok": True, "action": "pick" if is_pick else "place"}))
                t_cmd = time.time()
                # Flood 20 stale telemetry frames with ts from 50ms BEFORE command (buggy old client accepts ts >= t_cmd - 0.5!)
                for _ in range(20):
                    await send_tel(t_cmd - 0.05, False, "idle", False, "陈旧空闲遥测(干扰帧)")
                await asyncio.sleep(0.6)
                await send_tel(time.time(), True, "running", False, "执行中")
                await asyncio.sleep(0.6)
                if is_pick:
                    await send_tel(time.time(), False, "holding_unverified", False, "已抬起但桥自检未核验")
                else:
                    await send_tel(time.time(), False, "done", False, "轻放完成")
    except Exception:
        pass


async def main():
    async with websockets.serve(handle, "127.0.0.1", 19093, max_size=1024 * 1024):
        print("MOCK_RACE_BRIDGE_READY 19093", flush=True)
        await asyncio.Future()


asyncio.run(main())
