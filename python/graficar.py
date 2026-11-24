import argparse
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.ticker import FormatStrFormatter, MultipleLocator
import serial


BAUDRATE = 460800
ADC_FULL_SCALE_MV = 781.8
ACS712_SENSITIVITY_MV_PER_A = 100.0


def main():
    parser = argparse.ArgumentParser(
        description="Grafica en tiempo real la corriente de los canales ADC activos."
    )
    parser.add_argument("puerto", help="Puerto del ESP32, por ejemplo COM5")
    parser.add_argument("--delay", type=float, default=2.0,
                        help="Espera al abrir el puerto para permitir el reinicio")
    parser.add_argument("--periodos", type=int, choices=(4, 5, 6), default=5,
                        help="Cantidad de periodos de 60 Hz visibles (4, 5 o 6)")
    parser.add_argument("--sensibilidad", type=float,
                        default=ACS712_SENSITIVITY_MV_PER_A,
                        help="Sensibilidad del ACS712 en mV/A (por defecto 100)")
    parser.add_argument("--offset-mv", type=float, default=0.0,
                        help="Offset diferencial de cero corriente en mV")
    args = parser.parse_args()

    if args.delay < 0 or args.sensibilidad <= 0:
        parser.error("--delay debe ser >= 0 y --sensibilidad debe ser > 0")

    periodo_s = 1.0 / 60.0
    ventana_s = args.periodos * periodo_s
    channel_data = {}
    channel_lines = {}
    rx_buffer = bytearray()
    first_timestamp_us = [None]
    latest_elapsed_s = [0.0]
    stop_sent = [False]

    with serial.Serial(args.puerto, BAUDRATE, timeout=0) as esp:
        def send_stop():
            if not stop_sent[0] and esp.is_open:
                esp.write(b"STOP\n")
                esp.flush()
                stop_sent[0] = True
                print("Se envió STOP.")

        try:
            time.sleep(args.delay)
            esp.reset_input_buffer()
            esp.write(b"WRITE\n")
            esp.flush()
            time.sleep(0.2)
            esp.reset_input_buffer()
            esp.write(b"START\n")
            esp.flush()

            fig, ax = plt.subplots(figsize=(12, 5))
            ax.set_title(
                f"Corriente en tiempo real - MCP3914 ({args.periodos} periodos)"
            )
            ax.set_xlabel("Tiempo (s)")
            ax.set_ylabel("Corriente (A)")
            ax.xaxis.set_major_locator(MultipleLocator(periodo_s))
            ax.xaxis.set_major_formatter(FormatStrFormatter("%.3f"))
            ax.grid(True)
            fig.tight_layout()

            def update(_frame):
                waiting = esp.in_waiting
                if waiting:
                    rx_buffer.extend(esp.read(waiting))

                while b"\n" in rx_buffer:
                    end = rx_buffer.index(b"\n")
                    message = bytes(rx_buffer[:end]).strip()
                    del rx_buffer[:end + 1]

                    try:
                        fields = message.decode("ascii").split(",")
                        if len(fields) != 4 or fields[0] != "D":
                            continue
                        channel = int(fields[1])
                        timestamp_us = int(fields[2])
                        raw = int(fields[3])
                    except (UnicodeDecodeError, ValueError):
                        continue

                    if not 0 <= channel <= 7:
                        continue
                    if first_timestamp_us[0] is None:
                        first_timestamp_us[0] = timestamp_us
                    elapsed_s = (timestamp_us - first_timestamp_us[0]) / 1_000_000.0
                    latest_elapsed_s[0] = max(latest_elapsed_s[0], elapsed_s)
                    voltage_mv = (raw / 8388608.0) * ADC_FULL_SCALE_MV
                    current_a = (voltage_mv - args.offset_mv) / args.sensibilidad
                    if channel not in channel_data:
                        channel_data[channel] = (
                            deque(maxlen=2000),
                            deque(maxlen=2000),
                        )
                        (channel_lines[channel],) = ax.plot(
                            [], [], label=f"CH{channel}", linewidth=0.9,
                            marker=".", markersize=2
                        )
                        ax.legend(loc="upper right")
                    channel_times, channel_currents = channel_data[channel]
                    channel_times.append(elapsed_s)
                    channel_currents.append(current_a)

                for channel, plot_line in channel_lines.items():
                    channel_times, channel_currents = channel_data[channel]
                    plot_line.set_data(channel_times, channel_currents)
                if first_timestamp_us[0] is not None:
                    right = max(ventana_s, latest_elapsed_s[0])
                    ax.set_xlim(max(0.0, right - ventana_s), right)
                    ax.relim()
                    ax.autoscale_view(scalex=False, scaley=True)
                return tuple(channel_lines.values())

            def close_window(_event):
                send_stop()
                plt.close(fig)

            def on_close(_event):
                send_stop()

            fig.canvas.mpl_connect("close_event", on_close)
            fig.canvas.mpl_connect("key_press_event", close_window)
            animation = FuncAnimation(
                fig, update, interval=20, blit=False, cache_frame_data=False
            )
            plt.show()
            del animation
        finally:
            send_stop()


if __name__ == "__main__":
    main()
