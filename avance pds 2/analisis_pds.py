#!/usr/bin/env python3
"""PDS Etapa 2 - herramientas en el PC para el ESP32-S3 (firmware PDS_ETAPA2.ino).

Uso (cierra el monitor serie del Arduino antes):
  python analisis_pds.py validar COM5            # FFT del ESP32 vs NumPy + comparacion de ventanas
  python analisis_pds.py espectrograma COM5 15   # captura 15 s y grafica el espectrograma
  python analisis_pds.py vivo COM5               # espectro + espectrograma en vivo
Por defecto usa senal sintetica (tono / chirp) para tener entrada conocida. Agrega --mic
para usar el microfono real (ej: reproducir un barrido desde el celular).
Requiere: pip install pyserial numpy scipy matplotlib
"""
import sys, time
import numpy as np
import serial
import matplotlib.pyplot as plt
from scipy.signal import get_window

BAUD = 921600
NOMBRES = ["rect", "hann", "hamming"]
SCIPY = {"rect": "boxcar", "hann": "hann", "hamming": "hamming"}


def abrir(port):
    s = serial.Serial(port, BAUD, timeout=2)
    time.sleep(2.0)                      # el ESP32 puede reiniciarse al abrir el puerto
    s.reset_input_buffer()
    return s


def linea(s):
    return s.readline().decode(errors="ignore").strip()


def validar(s, mic):
    s.write(b"b")                        # modo benchmark: no inunda el puerto
    s.write(b"m" if mic else b"t")
    time.sleep(1.0)
    s.reset_input_buffer()
    s.write(b"v")
    x, R, fs, N = None, {}, 16000, 1024
    t0 = time.time()
    while len(R) < 3 and time.time() - t0 < 20:
        l = linea(s)
        if l.startswith("V,"):
            _, fs, N = l.split(","); fs, N = int(fs), int(N)
        elif l.startswith("X,"):
            x = np.array([float(v) for v in l.split(",")[1:] if v])
        elif l.startswith("R,"):
            p = l.split(",")
            R[p[1]] = np.array([float(v) for v in p[2:] if v])
    if x is None or len(R) < 3:
        sys.exit("No llegaron los datos del volcado. Revisa puerto y baudios.")

    f = np.arange(N // 2 + 1) * fs / N
    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    for a, n in zip(ax, NOMBRES):
        w = get_window(SCIPY[n], N)                       # ventana periodica (igual que el firmware)
        ref = 2 * np.abs(np.fft.rfft(x * w)) / w.sum()
        ref[0] /= 2; ref[-1] /= 2
        err = np.max(np.abs(R[n] - ref))
        print(f"{n:8s} error maximo ESP32 vs NumPy = {err:.2e} (fraccion de fondo de escala) | "
              f"pico ESP32 = {f[np.argmax(R[n])]:.1f} Hz")
        a.plot(f, 20 * np.log10(ref + 1e-9), label="Referencia (NumPy)")
        a.plot(f, 20 * np.log10(R[n] + 1e-9), "--", label="ESP32")
        a.set_title(f"Ventana {n}"); a.set_ylabel("dBFS"); a.set_ylim(-120, 5); a.grid(alpha=.3); a.legend()
    ax[-1].set_xlabel("Frecuencia (Hz)")
    fig.tight_layout(); fig.savefig("validacion_fft.png", dpi=150)

    plt.figure(figsize=(9, 5))                            # misma senal, 3 ventanas
    for n in NOMBRES:
        plt.plot(f, 20 * np.log10(R[n] + 1e-9), label=n)
    plt.xlabel("Frecuencia (Hz)"); plt.ylabel("dBFS"); plt.ylim(-120, 5); plt.grid(alpha=.3)
    plt.title(f"Fuga espectral: misma senal, df = {fs / N:.3f} Hz"); plt.legend()
    plt.tight_layout(); plt.savefig("comparacion_ventanas.png", dpi=150)
    plt.show()


def espectrograma(s, seg, mic):
    s.write(b"m" if mic else b"c")
    s.write(b"s")
    fs, N, hop = 16000, 1024, 512
    filas, t0 = [], time.time()
    while time.time() - t0 < seg:
        l = linea(s)
        if l.startswith("#CFG"):
            p = l.split(","); fs, N, hop = int(p[1]), int(p[2]), int(p[3])
        elif l.startswith("F,"):
            v = l.split(",")[3:]
            if len(v) == N // 2 + 1:
                filas.append([int(a) for a in v])
    s.write(b"b")
    S = np.array(filas).T
    np.savetxt("espectrograma.csv", S, fmt="%d", delimiter=",")
    print(f"{S.shape[1]} cuadros capturados ({S.shape[1] / seg:.1f} cuadros/s)")
    plt.figure(figsize=(10, 5))
    plt.imshow(S, aspect="auto", origin="lower", cmap="magma", vmin=-90, vmax=0,
               extent=[0, S.shape[1] * hop / fs, 0, fs / 2])
    plt.colorbar(label="dBFS"); plt.xlabel("Tiempo (s)"); plt.ylabel("Frecuencia (Hz)")
    plt.title(f"Espectrograma (STFT: N={N}, hop={hop}, Fs={fs} Hz)")
    plt.tight_layout(); plt.savefig("espectrograma.png", dpi=150); plt.show()


def vivo(s, mic):
    s.write(b"m" if mic else b"c")
    s.write(b"s")
    fs, N, hop, M = 16000, 1024, 512, 150
    f = np.arange(N // 2 + 1) * fs / N
    hist = np.full((N // 2 + 1, M), -100.0)
    plt.ion()
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 8))
    ln, = a1.plot(f, np.full_like(f, -100.0))
    a1.set_ylim(-100, 0); a1.set_xlabel("Hz"); a1.set_ylabel("dBFS"); a1.grid(alpha=.3)
    im = a2.imshow(hist, aspect="auto", origin="lower", cmap="magma", vmin=-90, vmax=0,
                   extent=[-M * hop / fs, 0, 0, fs / 2])
    a2.set_xlabel("Tiempo (s)"); a2.set_ylabel("Hz")
    while plt.fignum_exists(fig.number):
        n = 0
        while s.in_waiting and n < 20:
            l = linea(s); n += 1
            if l.startswith("F,"):
                v = l.split(",")[3:]
                if len(v) == N // 2 + 1:
                    hist = np.roll(hist, -1, axis=1); hist[:, -1] = [int(a) for a in v]
        ln.set_ydata(hist[:, -1]); im.set_data(hist)
        plt.pause(0.03)
    s.write(b"b")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(__doc__); sys.exit()
    cmd, port = sys.argv[1], sys.argv[2]
    mic = "--mic" in sys.argv
    extra = [a for a in sys.argv[3:] if a != "--mic"]
    s = abrir(port)
    if cmd == "validar":
        validar(s, mic)
    elif cmd == "espectrograma":
        espectrograma(s, float(extra[0]) if extra else 15.0, mic)
    elif cmd == "vivo":
        vivo(s, mic)
    else:
        print(__doc__)
