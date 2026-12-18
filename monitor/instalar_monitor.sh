#!/bin/bash
# Instala nano-monitor como servicio de usuario. Requiere nano_monitor.py y nano_ver.py en ~/
set -e
sudo apt install -y python3-serial python3-paho-mqtt mosquitto-clients
chmod +x ~/nano_monitor.py ~/nano_ver.py
mkdir -p ~/.config/systemd/user ~/nano_logs
cat > ~/.config/systemd/user/nano-monitor.service <<'UNIT'
[Unit]
Description=Monitor del Nano del portillon (log + MQTT)
After=network.target

[Service]
ExecStart=/usr/bin/python3 %h/nano_monitor.py
Restart=always
RestartSec=3

[Install]
WantedBy=default.target
UNIT
sudo loginctl enable-linger "$USER"
systemctl --user daemon-reload
systemctl --user enable --now nano-monitor
grep -q "# NANO_MONITOR" ~/.bashrc || cat >> ~/.bashrc <<'BRC'
# NANO_MONITOR
export PATH=$HOME/.local/bin:$PATH
NANO_FQBN=arduino:avr:nano:cpu=atmega328old
nano-puerto() { ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1; }
alias nano-log='~/nano_ver.py'
alias nano-hoy='less +G ~/nano_logs/$(date +%F).log'
alias nano-buscar='grep -h --color=auto'
alias nano-monitor='systemctl --user status nano-monitor --no-pager'
nano-directo() { systemctl --user stop nano-monitor; ~/nano_term.py "$@"; systemctl --user start nano-monitor; }
nano-subir() {
  systemctl --user stop nano-monitor
  local p=$(nano-puerto)
  if [ -z "$p" ]; then echo "Nano no conectado"; systemctl --user start nano-monitor; return 1; fi
  arduino-cli compile --fqbn $NANO_FQBN "$1" && arduino-cli upload -p "$p" --fqbn $NANO_FQBN "$1"
  systemctl --user start nano-monitor
  sleep 2; ~/nano_ver.py
}
BRC
systemctl --user --no-pager status nano-monitor | head -5
echo "=== LISTO: source ~/.bashrc ==="
