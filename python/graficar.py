import argparse
import time
import msvcrt
import serial


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("puerto", help="Puerto del ESP32, por ejemplo COM5")
    parser.add_argument("--delay", type=float, default=2.0)
    args = parser.parse_args()

    with serial.Serial(args.puerto, 115200, timeout=0.1) as esp:
        try:
            time.sleep(args.delay)  # Permite que el ESP32 reinicie al abrir el puerto
            esp.write(b"WRITE\n")
            esp.flush()

            time.sleep(args.delay)
            esp.write(b"START\n")
            esp.flush()
            print("Adquisición activa. Pulsa cualquier tecla o Ctrl+C para detener.")

            while not msvcrt.kbhit():
                linea = esp.readline()
                if linea:
                    print(linea.decode(errors="replace").rstrip())

            msvcrt.getch()
        finally:
            esp.write(b"STOP\n")
            esp.flush()
            print("Se envió STOP.")


if __name__ == "__main__":
    main()