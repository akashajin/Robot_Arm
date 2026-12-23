import serial
import time

PORT = "COM10"   # Change this
BAUD = 9600

arduino = serial.Serial(PORT, BAUD, timeout=1)

time.sleep(2)

print("========================")
print("6 SERVO CONTROL")
print("========================")
print()
print("Format: servo angle")
print("Example: 3 120")
print()
print("Type q to quit")
print()

while True:

    command = input("> ").strip()

    if command.lower() == "q":
        break

    parts = command.split()

    if len(parts) != 2:
        print("Use: servo angle")
        print("Example: 3 120")
        continue

    try:
        servo = int(parts[0])
        angle = int(parts[1])

        if not 1 <= servo <= 6:
            print("Servo must be 1-6")
            continue

        if not 0 <= angle <= 180:
            print("Angle must be 0-180")
            continue

        message = f"{servo} {angle}\n"

        arduino.write(message.encode())

        print(f"Servo {servo} -> {angle}°")

    except ValueError:
        print("Enter numbers only.")

arduino.close()