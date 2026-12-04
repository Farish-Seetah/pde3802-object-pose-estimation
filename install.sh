#!/bin/bash
# One-step setup on Linux or Raspberry Pi (64-bit): pixi, camera access, ROS 2 env, build.
# Usage (from the repo folder): bash install.sh
# ROS 2 Jazzy comes from RoboStack via pixi.toml, so no apt ROS install is needed. Safe to run again.
set -e

cd "$(dirname "$0")"

echo "== pixi =="
if [ ! -x "$HOME/.pixi/bin/pixi" ]; then
    # Official installer from pixi.sh; adds ~/.pixi/bin to PATH in ~/.bashrc.
    curl -fsSL https://pixi.sh/install.sh | bash
fi
PIXI="$HOME/.pixi/bin/pixi"

echo "== Camera access =="
# Needed to open /dev/video0 without sudo (takes effect after logging in again).
sudo usermod -aG video "$USER"
# In WSL the attached webcam can get the wrong group, so force it to 'video'.
echo 'SUBSYSTEM=="video4linux", GROUP="video", MODE="0660"' | sudo tee /etc/udev/rules.d/99-webcam.rules > /dev/null

echo "== ROS 2 environment (first time is a large download) =="
"$PIXI" install

echo "== Build =="
"$PIXI" run build

echo ""
echo "Done. Open a new terminal, then from this folder run:"
echo "  pixi run launch"
