#!/usr/bin/env python3
"""Ver en vivo el log del Nano (a través de nano-monitor) y enviarle comandos. Salir: Ctrl-]"""
import datetime, os, select, sys, termios, tty
import paho.mqtt.client as mqtt

BASE = "portillon"
DIR_LOG = os.path.expanduser("~/nano_logs")
LINEAS_PREVIAS = 15
SALIR = b"\x1d"


def mostrar(texto):
    os.write(1, (texto + "\r\n").encode("utf-8", "replace"))


def al_conectar(c, *args):
    c.subscribe([(f"{BASE}/log", 0), (f"{BASE}/conexion", 0)])


def al_mensaje(c, datos, msg):
    texto = msg.payload.decode("utf-8", "replace")
    if msg.topic.endswith("/conexion"):
        mostrar(f"[monitor: {texto}]")
    else:
        mostrar(datetime.datetime.now().strftime("%H:%M:%S ") + texto)


def main():
    ruta = os.path.join(DIR_LOG, datetime.date.today().isoformat() + ".log")
    if os.path.exists(ruta):
        with open(ruta, encoding="utf-8", errors="replace") as f:
            previas = f.read().splitlines()[-LINEAS_PREVIAS:]
        print("--- últimas líneas de hoy ---")
        for l in previas:
            print(l)
        print("--- en vivo (salir con Ctrl-]) ---")
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        c = mqtt.Client()
    c.on_connect = al_conectar
    c.on_message = al_mensaje
    try:
        c.connect("localhost", 1883, 30)
    except Exception as e:
        print(f"No se pudo conectar a Mosquitto: {e}")
        sys.exit(1)
    c.loop_start()
    viejo = termios.tcgetattr(0)
    tty.setraw(0)
    try:
        while True:
            r, _, _ = select.select([0], [], [])
            ch = os.read(0, 1)
            if ch == SALIR:
                break
            c.publish(f"{BASE}/cmd", ch)
    finally:
        termios.tcsetattr(0, termios.TCSADRAIN, viejo)
        c.loop_stop()
        c.disconnect()
        print("\n[cerrado]")


if __name__ == "__main__":
    main()
