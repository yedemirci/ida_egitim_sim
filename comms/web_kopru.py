"""WebSocket köprüsü — ROS 2 telemetriyi tarayıcıya canlı yayınlar.

`gorev1_otonom.py` `/ida/telemetri` topic'ine (std_msgs/String, JSON) basıyor.
Bu node o topic'i dinler ve bağlı tüm tarayıcılara WebSocket ile iletir.
Ayrıca aynı port üzerinden yerleşik bir HTML gösterge panelini de sunar —
yani tarayıcıdan `http://<ip>:8765` açınca veri canlı akar.

TASARIM NOTU — SIFIR HARİCİ BAĞIMLILIK:
  WebSocket protokolü tamamen Python standart kütüphanesiyle (socket, hashlib,
  base64, struct, threading) elle yazıldı. `pip install websockets/flask/...`
  GEREKMEZ. Amaç: bu makinenin sistemini hiç değiştirmemek.

Çalıştırma (ROS source edilmiş terminalde, sim ayaktayken):
    source /opt/ros/jazzy/setup.bash
    python3 comms/web_kopru.py
    # özel port: python3 comms/web_kopru.py --ros-args -p port:=9000

Sonra tarayıcıda:  http://localhost:8765

Sim/donanım ayrımından BAĞIMSIZ: kaynak her zaman gorev1_otonom node'u
olduğu için Gazebo'da da, Jetson+Cube Orange'da da bu köprü değişmeden çalışır.
"""
import base64
import hashlib
import json
import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# WebSocket el sıkışma sabiti (RFC 6455)
_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _ws_accept_key(client_key: str) -> str:
    """Sec-WebSocket-Key -> Sec-WebSocket-Accept (RFC 6455 §4.2.2)."""
    digest = hashlib.sha1((client_key + _WS_GUID).encode()).digest()
    return base64.b64encode(digest).decode()


def _ws_text_frame(text: str) -> bytes:
    """Maskesiz server->client TEXT frame (RFC 6455 §5.2)."""
    payload = text.encode("utf-8")
    n = len(payload)
    header = bytearray([0x81])  # FIN=1, opcode=0x1 (text)
    if n <= 125:
        header.append(n)
    elif n <= 65535:
        header.append(126)
        header += struct.pack(">H", n)
    else:
        header.append(127)
        header += struct.pack(">Q", n)
    return bytes(header) + payload


class _WebSunucu:
    """Tek portlu sunucu: WebSocket yükseltmesi + statik HTML paneli.

    Arka planda daemon thread'de çalışır; ROS spin'i bloklamaz.
    `yayinla(text)` bağlı tüm WebSocket istemcilerine frame gönderir.
    """

    def __init__(self, node, host="0.0.0.0", port=8765):
        self.node = node
        self.host = host
        self.port = port
        self._clients = set()
        self._lock = threading.Lock()
        self._srv = None
        self._calisiyor = False
        self._son_veri = "{}"  # yeni bağlanan istemciye anında gönderilir

    # ---- yaşam döngüsü ----------------------------------------------------

    def baslat(self):
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((self.host, self.port))
        self._srv.listen(16)
        self._calisiyor = True
        threading.Thread(target=self._accept_loop, daemon=True).start()
        self.node.get_logger().info(
            f"🌐 Web köprüsü: http://localhost:{self.port}  "
            f"(WebSocket aynı portta)")

    def durdur(self):
        self._calisiyor = False
        try:
            if self._srv:
                self._srv.close()
        except Exception:
            pass
        with self._lock:
            for c in list(self._clients):
                try:
                    c.close()
                except Exception:
                    pass
            self._clients.clear()

    # ---- bağlantı kabul + yönlendirme ------------------------------------

    def _accept_loop(self):
        while self._calisiyor:
            try:
                conn, _ = self._srv.accept()
            except OSError:
                break  # sunucu kapandı
            threading.Thread(target=self._handle, args=(conn,),
                             daemon=True).start()

    def _handle(self, conn):
        try:
            conn.settimeout(5.0)
            istek = b""
            while b"\r\n\r\n" not in istek:
                parca = conn.recv(2048)
                if not parca:
                    conn.close()
                    return
                istek += parca
                if len(istek) > 65536:
                    conn.close()
                    return
            basliklar = istek.decode("latin-1", "ignore")
            if "upgrade: websocket" in basliklar.lower():
                self._ws_upgrade(conn, basliklar)
            else:
                self._http_html(conn)
        except Exception:
            try:
                conn.close()
            except Exception:
                pass

    # ---- WebSocket -------------------------------------------------------

    def _ws_upgrade(self, conn, basliklar):
        key = None
        for satir in basliklar.split("\r\n"):
            if satir.lower().startswith("sec-websocket-key:"):
                key = satir.split(":", 1)[1].strip()
                break
        if not key:
            conn.close()
            return
        cevap = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {_ws_accept_key(key)}\r\n\r\n"
        )
        conn.sendall(cevap.encode())
        conn.settimeout(None)
        with self._lock:
            self._clients.add(conn)
        # Yeni istemciye son bilinen durumu hemen gönder
        try:
            conn.sendall(_ws_text_frame(self._son_veri))
        except Exception:
            pass
        # Bağlantıyı canlı tut; kapanışı tespit etmek için oku (içeriği yok say)
        try:
            while self._calisiyor:
                veri = conn.recv(1024)
                if not veri:
                    break
                if veri[0] & 0x0F == 0x8:  # close frame
                    break
        except Exception:
            pass
        finally:
            with self._lock:
                self._clients.discard(conn)
            try:
                conn.close()
            except Exception:
                pass

    def yayinla(self, text):
        """Bağlı tüm WebSocket istemcilerine JSON metnini gönder."""
        self._son_veri = text
        frame = _ws_text_frame(text)
        with self._lock:
            olu = []
            for c in self._clients:
                try:
                    c.sendall(frame)
                except Exception:
                    olu.append(c)
            for c in olu:
                self._clients.discard(c)
                try:
                    c.close()
                except Exception:
                    pass

    # ---- statik HTML panel -----------------------------------------------

    def _http_html(self, conn):
        govde = _PANEL_HTML.encode("utf-8")
        cevap = (
            b"HTTP/1.1 200 OK\r\n"
            b"Content-Type: text/html; charset=utf-8\r\n"
            b"Content-Length: " + str(len(govde)).encode() + b"\r\n"
            b"Connection: close\r\n\r\n" + govde
        )
        try:
            conn.sendall(cevap)
        finally:
            conn.close()


class WebKopru(Node):
    """`/ida/telemetri` -> WebSocket köprüsü ROS 2 node'u."""

    def __init__(self):
        super().__init__("web_kopru")
        self.declare_parameter("port", 8765)
        self.declare_parameter("host", "0.0.0.0")
        port = int(self.get_parameter("port").value)
        host = str(self.get_parameter("host").value)

        self.sunucu = _WebSunucu(self, host=host, port=port)
        self.sunucu.baslat()

        self.create_subscription(String, "/ida/telemetri",
                                 self._telemetri_cb, 10)
        self.get_logger().info("✅ web_kopru hazır — /ida/telemetri dinleniyor")

    def _telemetri_cb(self, msg):
        self.sunucu.yayinla(msg.data)

    def destroy_node(self):
        try:
            self.sunucu.durdur()
        except Exception:
            pass
        super().destroy_node()


# Yerleşik gösterge paneli — tek dosyada, harici JS/CSS yok.
_PANEL_HTML = """<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>İDA Telemetri</title>
<style>
  :root { --bg:#0b1120; --kart:#16213a; --ana:#38bdf8; --ok:#22c55e;
          --uyari:#f59e0b; --hata:#ef4444; --metin:#e2e8f0; --sol:#94a3b8; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,sans-serif; background:var(--bg);
         color:var(--metin); padding:16px; }
  h1 { font-size:18px; margin:0 0 4px; }
  .durum-cubuk { display:flex; align-items:center; gap:10px; margin-bottom:14px;
                 font-size:13px; color:var(--sol); }
  .nokta { width:10px; height:10px; border-radius:50%; background:var(--hata); }
  .nokta.acik { background:var(--ok); }
  .izgara { display:grid; grid-template-columns:repeat(auto-fill,minmax(150px,1fr));
            gap:10px; }
  .kart { background:var(--kart); border-radius:10px; padding:12px 14px; }
  .kart .et { font-size:11px; color:var(--sol); text-transform:uppercase;
              letter-spacing:.5px; }
  .kart .dg { font-size:22px; font-weight:600; margin-top:4px; }
  .genis { grid-column:1/-1; }
  .rozet { display:inline-block; padding:4px 10px; border-radius:6px;
           font-weight:600; font-size:15px; }
  .yesil { background:rgba(34,197,94,.18); color:var(--ok); }
  .sari  { background:rgba(245,158,11,.18); color:var(--uyari); }
  .kirmizi { background:rgba(239,68,68,.18); color:var(--hata); }
  .mavi  { background:rgba(56,189,248,.18); color:var(--ana); }
  .pusula { width:90px; height:90px; border:3px solid var(--ana);
            border-radius:50%; position:relative; margin-top:6px; }
  .ibre { position:absolute; left:50%; top:50%; width:3px; height:38px;
          background:var(--hata); transform-origin:bottom center;
          transform:translate(-50%,-100%) rotate(0deg); }
</style>
</head>
<body>
  <h1>🚤 İDA Otonom — Canlı Telemetri</h1>
  <div class="durum-cubuk">
    <span class="nokta" id="baglanti"></span>
    <span id="baglanti-yazi">bağlanıyor…</span>
    <span id="zaman"></span>
  </div>

  <div class="izgara">
    <div class="kart genis">
      <div class="et">Durum Makinesi</div>
      <div class="dg"><span class="rozet mavi" id="durum">—</span>
        <span class="rozet kirmizi" id="estop" style="display:none">E-STOP</span></div>
    </div>
    <div class="kart"><div class="et">Enlem</div><div class="dg" id="lat">—</div></div>
    <div class="kart"><div class="et">Boylam</div><div class="dg" id="lon">—</div></div>
    <div class="kart"><div class="et">Hız (m/s)</div><div class="dg" id="hiz">—</div></div>
    <div class="kart">
      <div class="et">Yön (°)</div><div class="dg" id="heading">—</div>
      <div class="pusula"><div class="ibre" id="ibre"></div></div>
    </div>
    <div class="kart"><div class="et">Waypoint</div><div class="dg" id="wp">—</div></div>
    <div class="kart"><div class="et">Geçiş Kapısı</div><div class="dg" id="gate">—</div></div>
    <div class="kart"><div class="et">Roll / Pitch (°)</div><div class="dg" id="rp">—</div></div>
    <div class="kart"><div class="et">Sol Motor</div><div class="dg" id="sol">—</div></div>
    <div class="kart"><div class="et">Sağ Motor</div><div class="dg" id="sag">—</div></div>
    <div class="kart"><div class="et">Sağlık</div><div class="dg" id="saglik">—</div></div>
    <div class="kart"><div class="et">Kamikaze Renk</div><div class="dg" id="kamikaze">—</div></div>
  </div>

<script>
const $ = id => document.getElementById(id);
let ws;
function baglan() {
  ws = new WebSocket("ws://" + location.host + "/");
  ws.onopen = () => {
    $("baglanti").classList.add("acik");
    $("baglanti-yazi").textContent = "bağlı";
  };
  ws.onclose = () => {
    $("baglanti").classList.remove("acik");
    $("baglanti-yazi").textContent = "kopuk — yeniden deneniyor…";
    setTimeout(baglan, 1000);
  };
  ws.onmessage = ev => {
    let d;
    try { d = JSON.parse(ev.data); } catch (e) { return; }
    if (!Object.keys(d).length) return;
    $("durum").textContent = d.durum_ad ?? d.durum ?? "—";
    $("estop").style.display = d.estop ? "inline-block" : "none";
    $("lat").textContent = (d.lat ?? 0).toFixed ? d.lat.toFixed(6) : d.lat;
    $("lon").textContent = (d.lon ?? 0).toFixed ? d.lon.toFixed(6) : d.lon;
    $("hiz").textContent = d.hiz_mps ?? "—";
    $("heading").textContent = d.heading_deg ?? "—";
    $("ibre").style.transform =
      "translate(-50%,-100%) rotate(" + (d.heading_deg ?? 0) + "deg)";
    $("wp").textContent = (d.wp_index ?? "—") + " / " + (d.wp_toplam ?? "—");
    $("gate").textContent = d.gate_count ?? "—";
    $("rp").textContent = (d.roll_deg ?? "—") + " / " + (d.pitch_deg ?? "—");
    $("sol").textContent = d.sol_motor ?? "—";
    $("sag").textContent = d.sag_motor ?? "—";
    const s = $("saglik");
    s.textContent = d.saglik_ok ? "OK" : "BEKLE";
    s.className = "dg " + (d.saglik_ok ? "" : "");
    s.style.color = d.saglik_ok ? "var(--ok)" : "var(--uyari)";
    $("kamikaze").textContent = d.kamikaze_renk ?? "—";
    if (d.zaman) {
      const t = new Date(d.zaman * 1000);
      $("zaman").textContent = "son veri: " + t.toLocaleTimeString();
    }
  };
}
baglan();
</script>
</body>
</html>
"""


def main(args=None):
    rclpy.init(args=args)
    node = WebKopru()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
