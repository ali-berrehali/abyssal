<!-- Copyright (C) 2026 Ali Berrehail -->
# Abyssal on Voxl-2

This directory provides a systemd service file for Abyssal on Voxl2
by ModalAI

To build use:

- ./waf configure --board QURT
- ./waf copter

To install copy files as follows:

- voxl-abyssal.service to /etc/systemd/system/
- voxl-abyssal to /usr/bin/
- build/QURT/abyssal to /usr/bin/
- build/QURT/bin/arducopter to /usr/lib/rfsa/adsp/Abyssal.so
- copy the right parameter file from Tools/Frame_params/ModalAI/ to /data/APM/defaults.parm

You can then use:

- systemctl enable voxl-abyssal.service
- systemctl start voxl-abyssal
