# Monitor serial del Nano (Raspberry Pi)

Servicio para la Raspberry Pi que mantiene abierto el puerto serial del Arduino Nano. Guarda el log con fecha y hora reales, publica los eventos por MQTT y permite enviar comandos al Nano sin reiniciarlo.

## Por qué existe

El Nano no tiene reloj, y cada vez que se abre su puerto serial se reinicia. Este servicio deja el puerto abierto todo el tiempo, así que se puede revisar el log del día o mirarlo en vivo sin afectar la alarma.

## Archivos

| Archivo | Función |
| --- | --- |
| `nano_monitor.py` | Servicio: lee el puerto, escribe `~/nano_logs/AAAA-MM-DD.log` y publica en MQTT |
| `nano_ver.py` | Muestra el log en vivo y envía al Nano cada tecla que escribes. Se sale con `Ctrl-]` |
| `instalar_monitor.sh` | Instala dependencias, crea el servicio systemd de usuario y agrega los alias |

## Temas MQTT

| Tema | Contenido |
| --- | --- |
| `portillon/log` | Cada línea del Nano |
| `portillon/evento` | Alarmas, gracias, pasos, avisos y arranques |
| `portillon/estado` | Último estado (retenido) |
| `portillon/reinicio` | Fecha y hora del último arranque del Nano (retenido) |
| `portillon/conexion` | Estado de la conexión con el Nano (retenido) |
| `portillon/cmd` | Comandos hacia el Nano |

## Instalación

Copia los tres archivos a la carpeta personal de la Pi y ejecuta:

```bash
bash ~/instalar_monitor.sh && source ~/.bashrc
```

## Comandos

| Comando | Qué hace |
| --- | --- |
| `nano-log` | Últimas líneas de hoy y log en vivo |
| `nano-hoy` | Log completo del día |
| `nano-buscar TEXTO ~/nano_logs/*.log` | Busca en todos los días guardados |
| `nano-subir carpeta` | Detiene el monitor, compila y sube el sketch, y vuelve a iniciar |
| `nano-monitor` | Estado del servicio |

`nano-directo` usa un script `nano_term.py` que no está incluido en este repositorio.

## Notas

- Los logs de más de 60 días se borran solos.
- Los avisos al celular por ntfy vienen desactivados. Se activan escribiendo un tema en `NTFY_TOPIC`.
- Sin internet, la Pi Zero no tiene una hora exacta y el reloj se desfasa.

## Tecnologías

Python, pyserial, paho-mqtt, Mosquitto, systemd, Bash.
