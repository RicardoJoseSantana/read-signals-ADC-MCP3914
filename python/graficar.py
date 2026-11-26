import argparse
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.ticker import FormatStrFormatter, MultipleLocator
import serial


BAUDRATE = 921600
ADC_FULL_SCALE_MV = 800.0
CURRENT_CHANNELS = {7: "ia", 6: "ib", 5: "ic"}
VOLTAGE_CHANNELS = {3: "va", 2: "vb", 1: "vc"}
STREAM_CHANNELS = (7, 6, 5, 3, 2, 1)


def main():
    parser = argparse.ArgumentParser(
        description="Grafica corrientes y voltajes medidos en los pines del MCP3914."
    )
    parser.add_argument("puerto", help="Puerto del ESP32, por ejemplo COM5")
    parser.add_argument("--delay", type=float, default=2.0,
                        help="Espera al abrir el puerto para permitir el reinicio")
    parser.add_argument(
        "--desfase-voltaje-us", type=float, default=0.0,
        help=("Ajuste visual adicional para los canales de voltaje; "
              "positivo desplaza la señal a la derecha (por defecto: 0 us)")
    )
    window_group = parser.add_mutually_exclusive_group()
    window_group.add_argument("--ventana-ms", type=float,
                              help="Ancho temporal visible; por defecto 100 ms")
    window_group.add_argument("--periodos", type=int, choices=(4, 5, 6),
                              help="Compatibilidad: mostrar 4, 5 o 6 periodos de 60 Hz")
    args = parser.parse_args()

    if args.delay < 0 or (args.ventana_ms is not None and args.ventana_ms <= 0):
        parser.error("--delay debe ser >= 0 y --ventana-ms debe ser > 0")

    ventana_s = (
        args.periodos / 60.0 if args.periodos is not None
        else (args.ventana_ms or 100.0) / 1000.0
    )
    interval_desc = (
        f"{args.periodos} periodos de 60 Hz" if args.periodos is not None
        else f"{ventana_s * 1000.0:.0f} ms"
    )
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
                esp.write(b"STREAM OFF\n")
                esp.flush()
                stop_sent[0] = True
                print("Se enviaron STOP y STREAM OFF.")

        try:
            time.sleep(args.delay)
            esp.reset_input_buffer()
            esp.write(b"STREAM ON\n")
            esp.flush()
            time.sleep(0.05)
            esp.write(b"START\n")
            esp.flush()

            fig, (ax_i, ax_v) = plt.subplots(
                2, 1, figsize=(12, 7), sharex=True
            )
            fig.suptitle(f"MCP3914 — señales en pines ADC ({interval_desc})")
            ax_i.set_ylabel("Corrientes: salida del sensor (mV)")
            ax_v.set_ylabel("Voltajes: entrada diferencial (mV)")
            ax_v.set_xlabel("Tiempo (s)")
            for axis in (ax_i, ax_v):
                axis.xaxis.set_major_locator(MultipleLocator(ventana_s / 5.0))
                axis.xaxis.set_major_formatter(FormatStrFormatter("%.3f"))
                axis.grid(True)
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
                        if (
                            len(fields) != len(STREAM_CHANNELS) + 2
                            or fields[0] != "S"
                        ):
                            continue
                        timestamp_us = int(fields[1])
                        raw_values = [int(value) for value in fields[2:]]
                    except (UnicodeDecodeError, ValueError):
                        continue

                    if first_timestamp_us[0] is None:
                        first_timestamp_us[0] = timestamp_us
                    elapsed_s = (timestamp_us - first_timestamp_us[0]) / 1_000_000.0
                    for channel, raw in zip(STREAM_CHANNELS, raw_values):
                        if (
                            channel not in CURRENT_CHANNELS
                            and channel not in VOLTAGE_CHANNELS
                        ):
                            continue
                        channel_elapsed_s = elapsed_s
                        if channel in VOLTAGE_CHANNELS:
                            channel_elapsed_s += (
                                args.desfase_voltaje_us / 1_000_000.0
                            )
                        latest_elapsed_s[0] = max(
                            latest_elapsed_s[0], channel_elapsed_s
                        )
                        adc_mv = (raw / 8388608.0) * ADC_FULL_SCALE_MV
                        if channel not in channel_data:
                            channel_data[channel] = (
                                deque(maxlen=2000),
                                deque(maxlen=2000),
                            )
                            is_current = channel in CURRENT_CHANNELS
                            axis = ax_i if is_current else ax_v
                            label = (
                                CURRENT_CHANNELS[channel] if is_current
                                else VOLTAGE_CHANNELS[channel]
                            )
                            (channel_lines[channel],) = axis.plot(
                                [], [], label=f"{label} (CH{channel})", linewidth=0.9,
                                marker=".", markersize=2
                            )
                            axis.legend(loc="upper right")
                        channel_times, channel_values = channel_data[channel]
                        channel_times.append(channel_elapsed_s)
                        channel_values.append(adc_mv)

                for channel, plot_line in channel_lines.items():
                    channel_times, channel_values = channel_data[channel]
                    plot_line.set_data(channel_times, channel_values)
                if first_timestamp_us[0] is not None:
                    right = max(ventana_s, latest_elapsed_s[0])
                    ax_v.set_xlim(max(0.0, right - ventana_s), right)
                    for axis in (ax_i, ax_v):
                        axis.relim()
                        axis.autoscale_view(scalex=False, scaley=True)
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
