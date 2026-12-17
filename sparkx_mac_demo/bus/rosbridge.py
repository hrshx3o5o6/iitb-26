"""A read-only rosbridge-compatible websocket server (rosbridge v2 JSON protocol), used by the RESQ viewer.

Supports the viewer's operations: subscribe, unsubscribe, advertise (accepted, ignored).
Refuses publish and service calls. Serves 127.0.0.1 only. Throttling: throttle_rate in milliseconds per topic.

The server runs its own asyncio loop in a thread. publish() is safe to call from the simulation thread.
"""
import asyncio
import json
import threading
import time

import websockets


class Bridge:
    def __init__(self, host="127.0.0.1", port=9090):
        self.host, self.port = host, port
        self.loop = asyncio.new_event_loop()
        self.clients = {}                         # websocket -> {topic: (throttle_s, last_sent)}
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._serve, daemon=True)

    def start(self):
        self.thread.start()
        self.ready.wait(timeout=10)
        return self

    def _serve(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._main())

    async def _main(self):
        async with websockets.serve(self._handle, self.host, self.port, max_size=8 * 1024 * 1024):
            self.ready.set()
            await asyncio.Future()                # run forever

    async def _handle(self, ws):
        self.clients[ws] = {}
        try:
            async for raw in ws:
                try:
                    m = json.loads(raw)
                except ValueError:
                    continue
                op = m.get("op")
                if op == "subscribe":
                    self.clients[ws][m["topic"]] = (float(m.get("throttle_rate", 0)) / 1000.0, 0.0)
                elif op == "unsubscribe":
                    self.clients[ws].pop(m.get("topic"), None)
                elif op in ("advertise", "unadvertise"):
                    continue
                elif op in ("publish", "call_service", "advertise_service", "set_param"):
                    await ws.send(json.dumps({"op": "status", "level": "error",
                                              "msg": "this bridge is read-only: the viewer cannot publish or call services"}))
        except websockets.ConnectionClosed:
            pass
        finally:
            self.clients.pop(ws, None)

    def publish(self, topic, msg):
        """Send to every client subscribed to `topic`, respecting each client's throttle. Thread-safe."""
        asyncio.run_coroutine_threadsafe(self._send(topic, msg), self.loop)

    async def _send(self, topic, msg):
        now = time.monotonic()
        payload = None
        for ws, subs in list(self.clients.items()):
            if topic not in subs:
                continue
            throttle, last = subs[topic]
            if now - last < throttle:
                continue
            subs[topic] = (throttle, now)
            if payload is None:
                payload = json.dumps({"op": "publish", "topic": topic, "msg": msg})
            try:
                await ws.send(payload)
            except websockets.ConnectionClosed:
                self.clients.pop(ws, None)
