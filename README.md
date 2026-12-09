# Procesamiento de audio en tiempo real sobre ESP32-S3

Proyecto del curso Procesamiento Digital de Señales, Departamento de Ingeniería Eléctrica, Universidad de Concepción. Profesor: Daniel Sbarbaro.

Integrantes: Diego Durán Fuentes, Benjamín Rosales Sabag, Leandro Bascuñán Díaz.

La ESP32-S3 captura audio con un micrófono INMP441 por I2S, lo procesa y lo reproduce con un MAX98357A y un parlante. Un potenciómetro leído por un ADS1115 controla el volumen. El trabajo tiene tres etapas:

| Etapa | Archivo | Contenido |
|---|---|---|
| 1 | `Etapa1.ino` | Grabación y reproducción en ciclo, eliminación de DC, volumen por potenciómetro |
| 2 | `PDS_ETAPA2.ino` + `analisis_pds.py` | FFT de 1024 puntos, ventanas, STFT, espectrograma, detección de nota, benchmark y validación contra NumPy |
| 3 | `Etapa3.ino` | Pasa-bajos FIR (Hamming, 55 coeficientes) e IIR (Butterworth orden 8, bilineal) aplicados en vivo, barrido de atenuación y benchmark |

## Hardware

| Componente | Detalle |
|---|---|
| Placa | ESP32-S3-DevKitC-1 (módulo WROOM-1 o WROOM-1U) con PSRAM |
| Micrófono | INMP441, MEMS, salida I2S |
| Amplificador | MAX98357A, DAC I2S + clase D de 3 W |
| Parlante | 4 a 8 Ω, al menos 3 W |
| ADC | ADS1115, 16 bits, I2C |
| Potenciómetro | Lineal, entre 3,3 V y GND, cursor a A0 del ADS1115 |
| Cables | USB de datos, protoboard y jumpers |

La placa se alimenta por el puerto USB-to-UART, que también se usa para programarla y para la comunicación serie.

### Conexiones

| Módulo | Pin del módulo | ESP32-S3 |
|---|---|---|
| INMP441 | VDD | 3V3 |
| | GND | GND |
| | L/R | GND (canal izquierdo) |
| | SCK | GPIO 4 |
| | WS | GPIO 5 |
| | SD | GPIO 6 |
| MAX98357A | VIN | 5V |
| | GND | GND |
| | DIN | GPIO 7 |
| | BCLK | GPIO 15 |
| | LRC | GPIO 16 |
| | SD, GAIN | Sin conectar (amplificador habilitado, ganancia por defecto de 9 dB) |
| | OUT+ / OUT- | Parlante |
| ADS1115 | VDD | 3V3 |
| | GND | GND |
| | SDA | GPIO 17 |
| | SCL | GPIO 18 |
| | ADDR | GND (dirección 0x48) |
| | A0 | Cursor del potenciómetro |

La Etapa 2 solo usa el micrófono. Si el ADS1115 no responde, las etapas 1 y 3 siguen funcionando con el volumen fijo al 50 %.

## Software

### Firmware

1. Instala Arduino IDE 2.x.
2. En Gestor de placas, instala "esp32 by Espressif Systems" versión 3.0 o superior. Esa versión trae `ESP_I2S` y esp-dsp.
3. En Gestor de librerías, instala "Adafruit ADS1X15" y acepta instalar también "Adafruit BusIO".
4. Configura la placa en el menú Herramientas:

| Opción | Valor |
|---|---|
| Placa | ESP32S3 Dev Module |
| PSRAM | OPI PSRAM (módulos N8R8 / N16R8) o QSPI PSRAM (N4R2) |
| USB CDC On Boot | Disabled |
| Upload Speed | 921600 |

5. Conecta la placa por el puerto marcado UART y elige su puerto COM.

Arduino IDE exige que cada `.ino` esté en una carpeta con su mismo nombre (`Etapa1/Etapa1.ino`, etc.). Si abres un archivo suelto, el IDE ofrece crear la carpeta.

Si la carga no parte sola, mantén Boot, presiona Reset y suelta Boot.

### Python (Etapa 2)

Requiere Python 3.9 o superior.

```bash
pip install pyserial numpy scipy matplotlib
```

## Etapa 1: grabación y reproducción

Carga `Etapa1.ino` y abre el monitor serie a 115200 baudios. El firmware repite este ciclo:

1. Descarta los primeros bloques del micrófono mientras se estabiliza.
2. Graba durante `SEGUNDOS`. Cada muestra se toma de los 24 bits útiles del INMP441 con un desplazamiento de 14 bits (ganancia x4) y pasa por un pasa-altos `y[n] = x[n] - x[n-1] + 0,995 y[n-1]` que quita la componente continua.
3. Informa el nivel pico. Si queda bajo 200, avisa que revises el micrófono.
4. Reproduce lo grabado con ganancia `g = 4 p²`, donde `p` es la posición del potenciómetro (0 a 1). La ganancia se suaviza y la salida pasa por un limitador en ±32 000.
5. Espera 2 s y vuelve a empezar.

`FS` y `SEGUNDOS` se cambian al inicio del archivo. El buffer ocupa `FS · SEGUNDOS · 2` bytes. El firmware lo reserva en PSRAM y, si no hay, en RAM interna. Por eso la PSRAM tiene que estar habilitada en el IDE.

## Etapa 2: FFT y análisis espectral

Carga `PDS_ETAPA2.ino`. Parámetros:

| Parámetro | Valor |
|---|---|
| Fs | 16 kHz |
| N | 1024 puntos |
| Resolución Δf = Fs/N | 15,625 Hz |
| Duración de la ventana | 64 ms |
| Hop | 512 muestras (50 % de solapamiento) |
| Cuadros por segundo | 31,25 |

La captura corre en una tarea del núcleo 0 y la entrega al lazo principal en bloques de 512 muestras. Si el archivo `dsps_fft2r.h` está disponible, la FFT usa esp-dsp. Si no, usa una radix-2 propia. La amplitud se normaliza como `A[k] = 2|X[k]| / Σw[n]`, de modo que un seno a fondo de escala marca 1,0 (0 dBFS) con cualquier ventana.

### Comandos (monitor serie a 921600 baudios)

| Tecla | Acción |
|---|---|
| `m` / `t` / `c` | Fuente: micrófono, tono de 1007,8 Hz, barrido lineal de 100 Hz a 6 kHz en 5 s |
| `1` / `2` / `3` | Ventana: rectangular, Hann, Hamming |
| `p` | Espectro (0 a 2 kHz) para el Serial Plotter |
| `s` | Cuadros completos en dBFS como CSV (para Python) |
| `n` | Detección de nota (nombre, frecuencia, cents y nivel) |
| `b` | Benchmark cada 200 cuadros: tiempos de ventaneo, FFT y magnitud, cuadros por segundo y bloques perdidos |
| `v` | Envía un cuadro con las tres ventanas para validarlo |
| `a` | Autoprueba: ocho tonos sintéticos entre 82,41 Hz y 1760 Hz con las tres ventanas |
| `f` | Alterna entre FFT esp-dsp y FFT propia |
| `?` | Ayuda |

El detector de nota busca el máximo entre 60 Hz y 4 kHz, exige una amplitud mínima de 0,005 (unos -46 dBFS) y refina la frecuencia con interpolación parabólica sobre los tres bins centrales en dB.

### Scripts en el PC

Cierra el monitor serie del IDE antes de ejecutarlos. En Linux o macOS el puerto es del tipo `/dev/ttyUSB0` o `/dev/cu.usbserial-*`.

```bash
python analisis_pds.py validar COM5             # FFT de la ESP32 vs NumPy y comparación de ventanas
python analisis_pds.py espectrograma COM5 15    # captura 15 s y grafica el espectrograma
python analisis_pds.py vivo COM5                # espectro y espectrograma en vivo
```

Por defecto usan señal sintética (tono para `validar`, barrido para los otros dos). Agrega `--mic` para usar el micrófono, por ejemplo reproduciendo un barrido desde un celular.

| Comando | Archivos generados |
|---|---|
| `validar` | `validacion_fft.png`, `comparacion_ventanas.png` y el error máximo por ventana en consola |
| `espectrograma` | `espectrograma.csv`, `espectrograma.png` |
| `vivo` | Ninguno (ventana interactiva; se cierra para terminar) |

## Etapa 3: filtros FIR e IIR en vivo

Carga `Etapa3.ino` y abre el monitor serie a 115200 baudios. El audio se procesa en bloques de 128 muestras (8 ms a 16 kHz) en float32. El flujo es captura, filtrado, ganancia por potenciómetro con limitador y salida al parlante. Cada 2 s el firmware informa el RMS y el pico de entrada y salida, los µs por bloque y el volumen.

Ambos filtros son pasa-bajos con banda de paso hasta 1 kHz y al menos 40 dB de rechazo desde 2 kHz. Sus coeficientes se calculan en la placa al arrancar.

| | FIR | IIR |
|---|---|---|
| Diseño | Método de ventanas, Hamming, corte en 1500 Hz, ganancia DC = 1 | Butterworth con pre-distorsión y transformada bilineal, -3 dB en 1000 Hz |
| Orden | 54 (55 coeficientes, simétricos) | 8 (4 secciones de segundo orden) |
| Implementación | Buffer circular duplicado, sin operación módulo | Forma directa II transpuesta |
| Fase | Lineal, retardo constante de 27 muestras (1,69 ms) | No lineal |
| Costo | 55 MAC por muestra | 20 multiplicaciones por muestra |

### Comandos

| Tecla | Acción |
|---|---|
| `b` / `f` / `i` | Sin filtro, FIR, IIR (el modo inicial es FIR) |
| `t` | Alterna entre micrófono y tono de prueba |
| `+` / `-` | Sube o baja el tono 100 Hz (entre 100 Hz y 7900 Hz) |
| `s` | Barrido de 200 a 4000 Hz cada 200 Hz: potencia de entrada y salida, atenuación medida y teórica |
| `c` | Coeficientes, simetría del FIR, polos y estabilidad del IIR |
| `h` | Respuesta teórica en dB de ambos filtros de 0 a 8 kHz cada 100 Hz (CSV) |
| `p` | Benchmark: µs por bloque de cada modo, % del tiempo disponible y memoria |

Las salidas de `s` y `h` son CSV. Se pueden copiar del monitor serie y graficar.

Con micrófono y parlante cerca puede aparecer realimentación acústica. Trabaja con volumen bajo y el parlante alejado del micrófono.

## Resultados de referencia

Medidos sobre la placa. Sirven para comprobar que la réplica funciona.

| Medición | Valor |
|---|---|
| Error máximo FFT ESP32 vs NumPy | Del orden de 10⁻⁸ (redondeo float32) |
| FFT de 1024 puntos, esp-dsp / propia | ≈ 0,4 ms / ≈ 1,0 ms |
| Cuadro completo, esp-dsp / propia | ≈ 0,5 ms / ≈ 1,1 ms de los 32 ms disponibles, sin bloques perdidos |
| Detección de nota con Hann (autoprueba) | Error máximo 0,25 Hz (5,2 cents en 82,41 Hz) |
| Costo FIR | 160 µs por bloque (2,0 % del tiempo disponible) |
| Costo IIR | 84 µs por bloque (1,05 %) |
| Atenuación a 2000 Hz, FIR / IIR | -60,07 dB / -50,97 dB, igual a la teórica con diferencia máxima de 0,01 dB |

## Problemas frecuentes

| Síntoma | Causa probable |
|---|---|
| "ERROR: I2S microfono" o nivel pico casi cero | L/R del INMP441 sin conectar a GND, o SCK/WS/SD cambiados |
| "ERROR: sin memoria para la grabacion" | PSRAM deshabilitada en Herramientas |
| "AVISO: ADS1115 no encontrado" | SDA/SCL invertidos o ADDR sin conectar a GND |
| Caracteres basura en el monitor serie | Baudios distintos al del sketch (115200 en etapas 1 y 3, 921600 en la 2) |
| `analisis_pds.py` dice que no llegaron los datos | Monitor serie del IDE abierto, puerto equivocado o firmware de otra etapa cargado |
| Pitido continuo en la Etapa 3 | Realimentación acústica: baja el volumen o aleja el parlante |

## Repositorio

```bash
git clone https://github.com/diieglot/Proyecto-PDS.git
```
