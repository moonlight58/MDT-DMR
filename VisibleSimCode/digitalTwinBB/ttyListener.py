import serial

def main():
    port = "/dev/ttyUSB0"   # change if needed
    baud = 115200           # use the baud rate your blocks use

    try:
        ser = serial.Serial(port, baud, timeout=0.1)
        print(f"[OK] Listening on {port} at {baud} baud")
    except Exception as e:
        print(f"[ERROR] Could not open {port}: {e}")
        return

    try:
        while True:
            data = ser.readline()   # reads until newline or timeout
            if data:
                print("Received:", data.hex(' '), "| ASCII:", data.decode(errors="ignore"))
    except KeyboardInterrupt:
        print("\n[Stopped]")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
