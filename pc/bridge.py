"""Локальний міст Bluetooth LE між DX-BT24 і вебсторінкою машинки."""

import argparse
import asyncio
from collections import OrderedDict, deque
from concurrent.futures import TimeoutError as FutureTimeout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import threading
from time import monotonic
from urllib.parse import parse_qs, urlsplit
import webbrowser


WEB = Path(__file__).resolve().parents[1] / "web-demo"
SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb"
NOTIFY = "0000ffe1-0000-1000-8000-00805f9b34fb"
WRITE = "0000ffe2-0000-1000-8000-00805f9b34fb"
LEASE = 0.95
ANGLES = {-70, -35, 0, 35, 70}
MOTIONS = {-90, -70, -35, -1, 1, 35, 70, 90}
KEY_BYTES = {"stop": b"N", "up": b"F", "down": b"V", "left": b"L", "right": b"R"}
RECORDS = {
    "B": ("begin", ("time", "mode")),
    "E": ("echo", ("time", "cycle", "angle", "echoUs")),
    "D": ("drive", ("time", "cycle", "motion", "effort", "duration")),
    "M": ("moved", ("time", "cycle", "motion", "duration")),
    "X": ("end", ("time", "reason")),
}


def decode_record(line):
    fields = line.split(b",")
    try:
        kind, keys = RECORDS[fields[0].decode("ascii")]
        if len(fields) != len(keys) + 1:
            return None
        data = dict(zip(keys, (int(field) for field in fields[1:])))
    except (UnicodeError, KeyError, ValueError):
        return None
    if not 0 <= data["time"] <= 0xFFFFFFFF or not 0 <= data.get("cycle", 0) <= 27:
        return None
    if kind == "begin" and data["mode"] not in (0, 1):
        return None
    if kind == "echo" and (data["angle"] not in ANGLES or not 0 <= data["echoUs"] <= 10440):
        return None
    if kind in ("drive", "moved") and (data["motion"] not in MOTIONS or data["duration"] < 0):
        return None
    if kind == "drive" and not 1 <= data["effort"] <= 255:
        return None
    if kind == "end" and data["reason"] not in range(1, 7):
        return None
    return {"kind": kind, **data}


class Lines:
    def __init__(self):
        self.pending = bytearray()
        self.discarding = False

    def feed(self, chunk):
        for byte in chunk:
            if byte == 10:
                if self.pending and not self.discarding:
                    yield bytes(self.pending).strip()
                self.pending.clear()
                self.discarding = False
            elif not self.discarding:
                if len(self.pending) == 80:
                    self.pending.clear()
                    self.discarding = True
                else:
                    self.pending.append(byte)


async def discover(args):
    from bleak import BleakScanner

    data = await BleakScanner.discover(timeout=args.scan_seconds, return_adv=True)
    return [(device, advert.local_name or device.name or "") for device, advert in data.values()]


class Bridge:
    def __init__(self, args):
        self.args = args
        self.instance = secrets.token_hex(8)
        self.events = deque(maxlen=8192)
        self.event_id = 0
        self.client = None
        self.writer = None
        self.write_response = False
        self.ready = False
        self.running = False
        self.message = "Пошук Bluetooth-модуля…"
        self.owner = None
        self.mode = None
        self.last_lease = 0.0
        self.last_sequence = -1
        self.cancelled = OrderedDict()
        self.lock = asyncio.Lock()
        self.started = asyncio.Event()

    def append(self, event):
        self.event_id += 1
        self.events.append({**event, "id": self.event_id})

    def accept_record(self, event):
        if event["kind"] == "begin":
            self.running = True
            self.events.clear()
            self.started.set()
        elif event["kind"] == "end":
            self.running = False
            self.owner = None
            self.mode = None
        self.append(event)

    async def snapshot(self, after):
        return {
            "instance": self.instance,
            "ready": self.ready,
            "running": self.running,
            "leased": self.owner is not None,
            "message": self.message,
            "calibration": [self.args.forward_cm_s, self.args.left_deg_s, self.args.right_deg_s, self.args.reverse_cm_s],
            "events": [event for event in self.events if event["id"] > after],
        }

    async def send(self, payload):
        if self.client is None or self.writer is None or not self.client.is_connected:
            raise RuntimeError("Bluetooth-модуль від’єднано.")
        await asyncio.wait_for(self.client.write_gatt_char(self.writer, payload, response=self.write_response), 1.0)

    async def stop(self):
        self.owner = None
        self.mode = None
        await self.send(b"S")

    async def command(self, data):
        action = data.get("action")
        owner = data.get("owner")
        sequence = data.get("sequence")
        if not isinstance(owner, str) or not 8 <= len(owner) <= 64 or type(sequence) is not int or sequence < 0:
            raise ValueError("Некоректний ідентифікатор сторінки або номер команди.")
        async with self.lock:
            if not self.ready:
                raise RuntimeError("Очікуємо зв’язку з прошивкою Arduino.")
            if action == "stop":
                self.cancelled[owner] = max(sequence, self.cancelled.get(owner, -1))
                self.cancelled.move_to_end(owner)
                if len(self.cancelled) > 32:
                    self.cancelled.popitem(last=False)
                await self.stop()
                return
            if action == "start":
                mode = data.get("mode")
                if mode not in ("auto", "manual"):
                    raise ValueError("Невідомий режим.")
                if sequence <= self.cancelled.get(owner, -1):
                    raise RuntimeError("Запуск скасовано кнопкою «Стоп».")
                if self.owner is not None or self.running:
                    raise RuntimeError("Спочатку зупиніть поточний заїзд.")
                self.owner, self.mode = owner, mode
                self.last_sequence, self.last_lease = sequence, monotonic()
                try:
                    self.started.clear()
                    await self.send(b"HJ" if mode == "manual" else b"HB")
                    await asyncio.wait_for(self.started.wait(), 0.7)
                    self.last_lease = monotonic()
                except asyncio.TimeoutError:
                    await self.stop()
                    raise RuntimeError("Arduino не підтвердила початок заїзду.") from None
                except Exception:
                    self.owner, self.mode = None, None
                    raise
                return
            if action != "hold":
                raise ValueError("Невідома команда.")
            if owner != self.owner or monotonic() - self.last_lease >= LEASE:
                raise RuntimeError("Керування завершено. Запустіть новий заїзд.")
            if sequence <= self.last_sequence:
                return
            direction = data.get("direction", "stop")
            if not isinstance(direction, str) or direction not in KEY_BYTES:
                raise ValueError("Невідомий напрямок.")
            self.last_sequence, self.last_lease = sequence, monotonic()
            await self.send(b"H" + (KEY_BYTES[direction] if self.mode == "manual" else b""))

    async def linked(self, device):
        from bleak import BleakClient

        disconnected = asyncio.Event()
        loop = asyncio.get_running_loop()
        ack = asyncio.Event()
        lines = Lines()

        def notification(_sender, payload):
            for line in lines.feed(payload):
                if line == b"R,2":
                    ack.set()
                elif self.ready:
                    event = decode_record(line)
                    if event is not None:
                        self.accept_record(event)

        async with BleakClient(device, disconnected_callback=lambda _: loop.call_soon_threadsafe(disconnected.set), timeout=8) as client:
            self.client = client
            try:
                notify_uuid = normalize_uuid(self.args.notify)
                write_uuid = normalize_uuid(self.args.write)
                uart = client.services.get_service(SERVICE)
                # Характеристики відбираються за UUID і властивостями, а не за номером handle.
                scope = uart.characteristics if uart is not None else client.services.characteristics.values()
                receivers = [item for item in scope if item.uuid.lower() == notify_uuid and {"notify", "indicate"}.intersection(item.properties)]
                writers = [item for item in scope if item.uuid.lower() in (write_uuid, notify_uuid) and {"write", "write-without-response"}.intersection(item.properties)]
                writers.sort(key=lambda item: item.uuid.lower() != write_uuid)
                if len(receivers) != 1 or not writers:
                    raise RuntimeError("У DX-BT24 не знайдено UART-характеристик BLE. Перевірте UUID або параметри --notify/--write.")
                await client.start_notify(receivers[0], notification)
                for writer in writers:
                    self.writer = writer
                    self.write_response = "write-without-response" not in writer.properties
                    try:
                        await self.send(b"Q")
                        await asyncio.wait_for(ack.wait(), 1.3)
                        break
                    except Exception:
                        continue
                else:
                    raise RuntimeError("Модуль знайдено, але Arduino не підтвердила прошивку MashynkaMap (R,2).")
                await self.send(b"S")
                self.ready = True
                self.message = f"Під’єднано · {device.name or device.address}"
                print(self.message, flush=True)
                while not disconnected.is_set() and client.is_connected:
                    async with self.lock:
                        if self.owner is not None and monotonic() - self.last_lease >= LEASE:
                            await self.stop()
                    await asyncio.sleep(0.1)
            finally:
                self.ready = False
                self.owner, self.mode = None, None
                self.running = False
                if client.is_connected and self.writer is not None and ack.is_set():
                    try:
                        await self.send(b"S")
                    except Exception:
                        pass  # Прошивка зупинить привід за відсутності heartbeat.
                self.writer, self.client = None, None

    async def run(self):
        target = self.args.device.casefold()
        while True:
            try:
                matches = [(dev, name) for dev, name in await discover(self.args)
                           if target == dev.address.casefold() or target in name.casefold()]
                if len(matches) != 1:
                    if not matches:
                        raise RuntimeError(f"Модуль «{self.args.device}» не знайдено. Увімкніть машинку або виконайте --scan.")
                    raise RuntimeError("Знайдено кілька модулів. Запустіть із --device та адресою з --scan.")
                await self.linked(matches[0][0])
                self.message = "Bluetooth від’єднано. Відновлюємо зв’язок…"
            except Exception as exc:
                self.message = str(exc) or type(exc).__name__
                print(self.message, flush=True)
            await asyncio.sleep(2)


def normalize_uuid(value):
    value = value.lower()
    return f"0000{value}-0000-1000-8000-00805f9b34fb" if len(value) == 4 else value


def handler_for(bridge, loop, port):
    hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def allowed_host(self):
            return self.headers.get("Host", "").lower() in hosts

        def send_bytes(self, status, content, media_type):
            self.send_response(status)
            self.send_header("Content-Type", media_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(content)
            except OSError:
                pass

        def reply(self, status, data):
            self.send_bytes(status, json.dumps(data, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

        def wait_for(self, coroutine):
            future = asyncio.run_coroutine_threadsafe(coroutine, loop)
            try:
                return future.result(timeout=3)
            except FutureTimeout:
                future.cancel()
                raise RuntimeError("Вичерпано час очікування Bluetooth.") from None

        def do_GET(self):
            if not self.allowed_host():
                self.reply(403, {"error": "Доступ лише з цього комп’ютера."})
                return
            address = urlsplit(self.path)
            if address.path == "/state":
                try:
                    after = int(parse_qs(address.query).get("after", ["0"])[0])
                    self.reply(200, self.wait_for(bridge.snapshot(after)))
                except (ValueError, RuntimeError) as exc:
                    self.reply(400, {"error": str(exc)})
            elif address.path in ("/", "/live.js"):
                filename = "index.html" if address.path == "/" else "live.js"
                media = "text/html" if filename == "index.html" else "text/javascript"
                self.send_bytes(200, (WEB / filename).read_bytes(), f"{media}; charset=utf-8")
            else:
                self.reply(404, {"error": "Сторінку не знайдено."})

        def do_POST(self):
            if (not self.allowed_host() or self.headers.get("Origin") != f"http://{self.headers.get('Host')}"
                    or self.headers.get_content_type() != "application/json"):
                self.reply(403, {"error": "Команда дозволена лише з локальної сторінки."})
                return
            if self.path != "/command":
                self.reply(404, {"error": "Команду не знайдено."})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 1 <= size <= 512:
                    raise ValueError("Некоректний розмір команди.")
                self.connection.settimeout(2)
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("Очікуємо об’єкт JSON.")
                self.wait_for(bridge.command(data))
            except (ValueError, UnicodeError) as exc:
                self.reply(400, {"error": str(exc)})
            except Exception as exc:
                self.reply(409, {"error": str(exc) or type(exc).__name__})
            else:
                self.reply(200, {"ok": True})

    return Handler


async def serve(args):
    if args.scan:
        for device, name in await discover(args):
            print(f"{device.address}  {name or '(без назви)'}")
        return
    bridge = Bridge(args)
    handler = handler_for(bridge, asyncio.get_running_loop(), args.port)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = f"http://127.0.0.1:{args.port}/"
    print(f"Вебвікно машинки: {url}", flush=True)
    if not args.no_open:
        threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
    try:
        await bridge.run()
    finally:
        await asyncio.to_thread(server.shutdown)
        server.server_close()


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("Потрібне додатне скінченне число.")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", action="store_true", help="показати доступні BLE-модулі")
    parser.add_argument("--device", default="BT24", help="адреса BLE або частина назви модуля")
    parser.add_argument("--scan-seconds", type=positive, default=4.0)
    parser.add_argument("--notify", default=NOTIFY)
    parser.add_argument("--write", default=WRITE)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--forward-cm-s", type=positive, default=20.0)
    parser.add_argument("--left-deg-s", type=positive, default=90.0)
    parser.add_argument("--right-deg-s", type=positive, default=90.0)
    parser.add_argument("--reverse-cm-s", type=positive, default=20.0)
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not args.device.strip():
        parser.error("Укажіть порт 1–65535 і непорожню назву або адресу BLE-модуля.")
    try:
        import bleak  # noqa: F401
    except ImportError:
        parser.exit(1, "Встановіть залежності: python -m pip install -r requirements.txt\n")
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        parser.exit(1, f"Не вдалося запустити міст: {exc}\n")


if __name__ == "__main__":
    main()
