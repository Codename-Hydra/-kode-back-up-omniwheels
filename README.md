# Kode Back Up Omniwheels

Backup kode untuk proyek robot omniwheels (mecanum).

## Struktur File

```
├── controller.py            # Python controller (joystick + serial GUI)
├── ESP (OrangePi)/ESP.ino   # Firmware ESP dari OrangePi
└── ESP (NVME-Brone)/ESP.ino # Firmware ESP dari NVME/Brone
```

## Deskripsi

- **controller.py** — GUI controller berbasis Tkinter + Pygame untuk mengirim data joystick (vx, vy, rotasi) via serial ke ESP.
- **ESP.ino** — Firmware Arduino untuk ESP32 yang menerima data serial dan menggerakkan motor mecanum wheel.
