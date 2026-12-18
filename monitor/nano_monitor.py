#!/usr/bin/env python3
"""nano-monitor: mantiene abierto el puerto del Nano, guarda el log con fecha y hora,
publica en MQTT (Mosquitto local) y recibe comandos por MQTT.

Temas MQTT (BASE = portillon):
  portillon/log       cada línea del Nano
  portillon/evento    líneas de alarma, gracia, paso, aviso y arranque
  portillon/estado    último estado (retenido): DORMIDO, VIGILANDO, ALARMA, MANTENIMIENTO
  portillon/reinicio  fecha y hora del último arranque del Nano (retenido)
  portillon/conexion  conectado / nano desconectado / monitor caido (retenido)
  portillon/cmd       comandos hacia el Nano: e, s, x, 1-4, +, -, r, ?
"""
import datetime, glob, os, re, signal, sys, threading, time, urllib.request
import serial
import paho.mqtt.client as mqtt

BAUD = 115200
DIR_LOG = os.path.expanduser("~/nano_logs")
DIAS_LOG = 60                # se borran los logs más antiguos que esto
BROKER = "localhost"
BASE = "portillon"
NTFY_TOPIC = ""              # tema de ntfy.sh para avisos al celular ("" = desactivado)
NTFY_URL = "https://ntfy.sh/"

RE_ESTADO = re.compile(r"ESTADO -> (\w+)")
EVENTOS = ("[ALARMA]", "[GRACIA]", "[PASO]", "[AVISO]", "=== Alarma", "Reinicio por")

ser = None
lock = threading.Lock()
mq = None
ultimo_dia = None


# ---------- Log en archivo ----------
def escribir_log(linea):
    global ultimo_dia
    ahora = datetime.datetime.now()
    os.makedirs(DIR_LOG, exist_ok=True)
    dia = ahora.strftime("%Y-%m-%d")
    with open(os.path.join(DIR_LOG, dia + ".log"), "a", encoding="utf-8") as f:
        f.write(ahora.strftime("%H:%M:%S ") + linea + "\n")
    if dia != ultimo_dia:
        ultimo_dia = dia
        limpiar_logs()


def limpiar_logs():
    limite = time.time() - DIAS_LOG * 86400
    for ruta in glob.glob(os.path.join(DIR_LOG, "*.log")):
        try:
            if os.path.getmtime(ruta) < limite:
                os.remove(ruta)
        except OSError:
            pass


# ---------- MQTT ----------
def pub(tema, texto, retener=False):
    if mq is not None:
        try:
            mq.publish(f"{BASE}/{tema}", texto, retain=retener)
        except Exception:
            pass


def al_conectar(cliente, *args):
    cliente.subscribe(f"{BASE}/cmd")
    cliente.publish(f"{BASE}/conexion", "conectado" if ser else "esperando nano", retain=True)


def al_mensaje(cliente, datos, msg):
    enviar(msg.payload)


def nuevo_cliente():
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="nano-monitor")
    except AttributeError:   # paho-mqtt 1.x
        c = mqtt.Client(client_id="nano-monitor")
    c.will_set(f"{BASE}/conexion", "monitor caido", retain=True)
    c.on_connect = al_conectar
    c.on_message = al_mensaje
    c.reconnect_delay_set(1, 30)
    c.connect_async(BROKER, 1883, 30)
    c.loop_start()
    return c


# ---------- Aviso al celular (opcional) ----------
def avisar(texto):
    if not NTFY_TOPIC:
        return

    def tarea():
        try:
            req = urllib.request.Request(NTFY_URL + NTFY_TOPIC, data=texto.encode(),
                                         headers={"Title": "Portillon", "Priority": "high"})
            urllib.request.urlopen(req, timeout=10)
        except Exception as e:
            escribir_log(f"[MONITOR] aviso no enviado: {e}")

    threading.Thread(target=tarea, daemon=True).start()


# ---------- Serie ----------
def enviar(datos):
    with lock:
        if ser is not None:
            try:
                ser.write(datos)
            except Exception:
                pass


def buscar_puerto():
    forzado = os.environ.get("NANO_PUERTO")
    if forzado:
        return forzado if os.path.exists(forzado) else None
    p = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return p[0] if p else None


def limpiar(texto):
    return "".join(c for c in texto if c.isprintable() and c != "\ufffd").strip()


def procesar(linea):
    escribir_log(linea)
    pub("log", linea)
    m = RE_ESTADO.search(linea)
    if m:
        pub("estado", m.group(1), retener=True)
    if any(e in linea for e in EVENTOS):
        pub("evento", linea)
    if linea.startswith("=== Alarma"):
        pub("reinicio", datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), retener=True)
    if "[ALARMA] intrusion" in linea:
        avisar("Alarma: intrusion en el portillon")


def conexion(texto):
    escribir_log(f"[MONITOR] {texto}")
    pub("conexion", texto, retener=True)


def sesion(puerto):
    global ser
    s = serial.Serial(puerto, BAUD, timeout=1)
    with lock:
        ser = s
    conexion("conectado " + puerto)
    buf = b""
    try:
        while True:
            d = s.read(256)
            if not d:
                continue
            buf += d
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                texto = limpiar(linea.decode("utf-8", "replace"))
                if len(texto) >= 3:      # descarta la basura del arranque del Nano
                    procesar(texto)
    finally:
        with lock:
            ser = None
        try:
            s.close()
        except Exception:
            pass


def detener(*_):
    raise SystemExit


def main():
    global mq
    signal.signal(signal.SIGTERM, detener)
    mq = nuevo_cliente()
    conexion("monitor iniciado")
    esperando = False
    try:
        while True:
            puerto = buscar_puerto()
            if not puerto:
                if not esperando:
                    conexion("esperando nano")
                    esperando = True
                time.sleep(2)
                continue
            esperando = False
            try:
                sesion(puerto)
            except (serial.SerialException, OSError) as e:
                conexion(f"nano desconectado ({e.__class__.__name__})")
            time.sleep(2)
    except (SystemExit, KeyboardInterrupt):
        conexion("monitor detenido")
        time.sleep(0.3)
        mq.loop_stop()
        mq.disconnect()


if __name__ == "__main__":
    main()
