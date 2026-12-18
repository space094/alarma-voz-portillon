# Alarma de voz para portillones

Controlador con Arduino Nano que vigila un portillón peatonal cerrado y avisa con mensajes de voz y sirena cuando alguien entra por la salida. Lee el estado del portillón y tres fotoceldas para distinguir el sentido de paso, así que no confunde a quien sale normalmente con un intruso.

Versión de firmware: **v3.10** · Placa base: **v3.7** (simple faz)

## Qué resuelve

Con el portillón cerrado, una persona puede entrar por la salida sin que nadie lo note. El sistema detecta ese cruce, reproduce un mensaje de voz, activa la sirena y espera a que la persona salga. Si alguien queda dentro cuando el portillón cierra, recibe un aviso y puede salir sin disparar la alarma.

## Funciones principales

- **Sentido de paso con tres fotoceldas:** entrada, medio (en las hojas) y haz de salida. Cuenta el flujo normal, el contraflujo y los rezagados que cruzan justo después del cierre.
- **Mensajes de voz** desde una microSD (DFPlayer Mini + amplificador TPA3116D2).
- **Menú de ajustes por monitor serie:** 14 parámetros guardados en EEPROM, con mínimos, máximos y valores de fábrica. Se ajusta en terreno sin reprogramar.
- **Modo mantenimiento** con un pulsador tipo hongo enclavable.
- **Supervisión de fallas:** portillón abierto demasiado tiempo o haz cortado demasiado tiempo (cable cortado o fotocelda desalineada).
- **Falla segura:** la fotocelda de salida va en contacto NC, así que un cable cortado se ve como haz cortado.
- **Watchdog** y registro de la causa del último reinicio.

## Hardware

| Componente | Uso |
| --- | --- |
| Arduino Nano (ATmega328P, bootloader antiguo) | Lógica |
| DFPlayer Mini + microSD | Mensajes de voz |
| Amplificador TPA3116D2 + parlante 8 Ω | Volumen suficiente en terreno |
| Módulo PC817 (optoacopladores) | Lectura aislada de las fotoceldas |
| Módulos de relé | Señal de estado del portillón y sirena |
| 2 × LM2596 | 24 V → 12 V y 24 V → 5 V |
| Fuente 24 V | Alimentación general |

### Conexiones

| Pin | Señal |
| --- | --- |
| D2 | Haz de salida (opto, contacto NC) · libre = LOW |
| D3 | Estado del portillón (relé) · cerrado = LOW |
| D6 | Relé de la sirena |
| D7 | Hongo de mantenimiento (NC) |
| D9 | TX hacia el DFPlayer (con 1 kΩ) |
| A0 | Fotocelda de entrada (opto) |
| A1 | Fotocelda del medio (opto) |
| D13 | LED de estado |

El GND del Nano debe ir unido al negativo común de la fuente.

### Mensajes en la microSD

| Archivo | Mensaje |
| --- | --- |
| `/01/001.mp3` | Intrusión |
| `/01/002.mp3` | Aviso de cierre |
| `/01/003.mp3` | Mantenimiento |
| `/01/004.mp3` | Sistema activo |
| `/01/005.mp3` | Falla de señal |
| `/01/006.mp3` | Intrusión, segundo aviso |

## Estructura

```
firmware/alarma_voz_portillon_v3.10/   Sketch de Arduino
hardware/gerber/                       Gerber y taladros de la placa base v3.7 (una cara)
monitor/                               Servicio para Raspberry Pi: log con hora real y MQTT
```

## Compilar y cargar

```bash
cd firmware/alarma_voz_portillon_v3.10
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old .
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:nano:cpu=atmega328old .
```

## Decisiones de diseño

- La señal de estado se lee con un módulo de relé alimentado desde la propia tarjeta del portillón, para tener aislamiento real.
- Microcontrolador en vez de PLC: menor costo y soporte directo para los mensajes de voz.
- Ajustes en EEPROM, para que un técnico los cambie en terreno desde el monitor serie.
- Placa con módulos atornillados y bornes en los bordes, igual que el reemplazo por módulos que se hace en terreno.

## Cómo se desarrolló

Desarrollado con asistencia de IA. La definición del problema, las pruebas en banco y las decisiones de diseño son mías. Cada versión se probó con registros reales del monitor serie.
