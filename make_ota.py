import struct, sys

ver = int(sys.argv[1]) if len(sys.argv) > 1 else 2
with open(".pio/build/esp32c6_blind_motor/firmware.bin", "rb") as f:
    payload = f.read()

total_size = 56 + 6 + len(payload)
header = struct.pack(
    "<IHHHHHIH32sIHI",
    0x0BEEF11E,               # Zigbee OTA Magic
    0x0100,                   # Header version
    56,                       # Header length
    0x0000,                   # Field control
    0x1001,                   # Manufacturer (default in ZigbeeEP)
    0x1011,                   # Image Type (default in ZigbeeEP)
    ver,                      # New firmware version (> current)
    0x0002,                   # Zigbee PRO stack
    b"TubularMotor-25-ZB".ljust(32, b"\x00"),
    total_size,
    0x0000,                   # Tag: Upgrade Image
    len(payload)
)

out_name = f"blind_motor_v{ver}.ota"
with open(out_name, "wb") as f:
    f.write(header + payload)
print(f"Created: {out_name} ({total_size} bytes)")