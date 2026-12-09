// ESP32-S3 + INMP441  |  PDS Proyecto - ETAPA 2: FFT y analisis de senales
// Cubre: FFT de N puntos (esp-dsp) y validacion, Fs/N/resolucion, analizador en tiempo real,
//        ventanas (rect/Hann/Hamming), STFT con hop, espectrograma, deteccion de nota,
//        medicion de desempeno (ms por FFT, cuadros por segundo).
// Requiere: esp32 by Espressif >= 3.0. Si "dsps_fft2r.h" existe se usa esp-dsp (FFT optimizada
// para ESP32-S3); si no, usa una FFT radix-2 propia (tambien sirve para comparar tiempos).
// Monitor serie / Serial Plotter a 921600 baudios.
//
// COMANDOS (letra por el monitor serie):
//   Fuente : m = microfono   t = tono sintetico   c = chirp sintetico (barrido)
//   Ventana: 1 = rectangular 2 = Hann             3 = Hamming
//   Salida : p = Serial Plotter (espectro)   s = CSV de cuadros (espectrograma, para Python)
//            n = deteccion de nota           b = benchmark (tiempos)
//   Otros  : v = volcado de un cuadro p/ validar con Python   a = autoprueba de exactitud
//            f = alterna FFT esp-dsp / manual                 ? = ayuda

#include <ESP_I2S.h>
#if __has_include("dsps_fft2r.h")
  #include "dsps_fft2r.h"
  #define HAY_ESPDSP 1
#else
  #define HAY_ESPDSP 0
#endif

// ---------- Pines (los mismos de la Etapa 1) ----------
#define MIC_BCLK 4    // INMP441 SCK
#define MIC_WS   5    // INMP441 WS
#define MIC_SD   6    // INMP441 SD

// ---------- Parametros de analisis ----------
const uint32_t FS   = 16000;            // Fs: cubre voz hasta 8 kHz
const int      N    = 1024;             // puntos de la FFT (potencia de 2)
const int      HOP  = 512;              // avance entre cuadros (50 % de solapamiento)
const int      NBINS = N / 2 + 1;       // bins utiles 0..Fs/2
const float    DF   = (float)FS / N;    // resolucion en frecuencia = 15.625 Hz
// Ventana temporal = N/Fs = 64 ms; cuadros por segundo (entrada) = Fs/HOP = 31.25

const float TONO_HZ   = 1007.8f;        // tono sintetico: ~ a medio bin de 1000 Hz (peor caso de fuga)
const float CHIRP_F0  = 100.0f;         // barrido lineal 100 Hz -> 6 kHz en 5 s (se repite)
const float CHIRP_F1  = 6000.0f;
const float CHIRP_T   = 5.0f;
const int   PLOT_BINS = 128;            // bins que se envian al Serial Plotter (0 .. ~2 kHz)
const float UMBRAL_NOTA = 0.005f;       // amplitud minima para declarar nota (~ -46 dBFS)

enum { M_PLOT, M_CSV, M_NOTA, M_BENCH };
const char *VNOM[3] = {"rect", "hann", "hamming"};

I2SClass i2sMic;

volatile int fuente = 0;                // 0 = mic, 1 = tono, 2 = chirp
volatile int modo   = M_PLOT;
int  ventana = 1;                       // 0 rect, 1 hann, 2 hamming
bool usaDsp  = HAY_ESPDSP;
bool pedirVolcado = false;

// ---------- Buffers ----------
const int POOL = 8;
int16_t pool[POOL][HOP];                // bloques de audio entre la tarea de captura y el analisis
QueueHandle_t cola;
volatile uint32_t overruns = 0;         // bloques perdidos (el analisis no alcanzo)

static float xbuf[N];                   // ultimas N muestras (ventana deslizante), escala +-1
static float win[3][N];
static float cg[3];                     // ganancia coherente = suma(w)
static float fftbuf[2 * N] __attribute__((aligned(16)));
static float mag[NBINS];                // amplitud normalizada (senoide a fondo de escala = 1.0)
static char  linea[3200];
uint32_t nCuadro = 0;
uint32_t tVent = 0, tFft = 0, tMag = 0; // microsegundos del ultimo calculo

// ============================================================
//  Captura (nucleo 0): mic I2S o senal sintetica, en bloques de HOP muestras
// ============================================================
void tareaAudio(void *pv) {
  int32_t raw[HOP];
  int widx = 0;
  float dcX = 0, dcY = 0;
  double fase = 0;
  uint32_t nGen = 0;

  for (int k = 0; k < 4; k++) i2sMic.readBytes((char *)raw, sizeof(raw));  // descarta arranque del mic

  for (;;) {
    int16_t *dst = pool[widx];
    if (fuente == 0) {
      i2sMic.readBytes((char *)raw, sizeof(raw));
      for (int i = 0; i < HOP; i++) {
        float x = (float)(raw[i] >> 14);            // igual que la Etapa 1 (ganancia x4)
        float y = x - dcX + 0.995f * dcY;           // quita DC
        dcX = x; dcY = y;
        dst[i] = (int16_t)constrain(y, -32767.0f, 32767.0f);
      }
    } else {
      uint32_t perChirp = (uint32_t)(CHIRP_T * FS);
      for (int i = 0; i < HOP; i++) {
        float f = TONO_HZ;
        if (fuente == 2) {
          float t = (nGen % perChirp) / (float)FS;
          f = CHIRP_F0 + (CHIRP_F1 - CHIRP_F0) * t / CHIRP_T;
        }
        fase += 2.0 * PI * f / FS;
        if (fase > 2.0 * PI) fase -= 2.0 * PI;
        dst[i] = (int16_t)(0.5f * 32767.0f * sin(fase));
        nGen++;
      }
      vTaskDelay(pdMS_TO_TICKS(1000UL * HOP / FS));  // emula tiempo real (32 ms por bloque)
    }
    if (xQueueSend(cola, &widx, 0) == pdTRUE) widx = (widx + 1) % POOL;
    else overruns++;
  }
}

// ============================================================
//  FFT
// ============================================================
void fftManual(float *d) {               // radix-2 iterativa, d = [re0,im0,re1,im1,...]
  for (int i = 1, j = 0; i < N; i++) {
    int bit = N >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float tr = d[2 * i], ti = d[2 * i + 1];
      d[2 * i] = d[2 * j]; d[2 * i + 1] = d[2 * j + 1];
      d[2 * j] = tr;       d[2 * j + 1] = ti;
    }
  }
  for (int len = 2; len <= N; len <<= 1) {
    float ang = -2.0f * PI / len, wr = cosf(ang), wi = sinf(ang);
    for (int i = 0; i < N; i += len) {
      float cr = 1, ci = 0;
      for (int j = 0; j < len / 2; j++) {
        int a = i + j, b = i + j + len / 2;
        float tr = d[2 * b] * cr - d[2 * b + 1] * ci;
        float ti = d[2 * b] * ci + d[2 * b + 1] * cr;
        d[2 * b] = d[2 * a] - tr;  d[2 * b + 1] = d[2 * a + 1] - ti;
        d[2 * a] += tr;            d[2 * a + 1] += ti;
        float ncr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr; cr = ncr;
      }
    }
  }
}

void fftComplejo(float *d) {
#if HAY_ESPDSP
  if (usaDsp) { dsps_fft2r_fc32(d, N); dsps_bit_rev_fc32(d, N); return; }
#endif
  fftManual(d);
}

void iniciarVentanas() {                 // ventanas periodicas (igual que scipy.signal.get_window)
  for (int w = 0; w < 3; w++) cg[w] = 0;
  for (int i = 0; i < N; i++) {
    float c = cosf(2.0f * PI * i / N);
    win[0][i] = 1.0f;
    win[1][i] = 0.5f - 0.5f * c;         // Hann
    win[2][i] = 0.54f - 0.46f * c;       // Hamming
    for (int w = 0; w < 3; w++) cg[w] += win[w][i];
  }
}

// Espectro de amplitud de x[0..N-1] con la ventana w. Mide tiempos de cada etapa.
void calcularEspectro(const float *x, int w, float *out) {
  uint32_t t0 = micros();
  for (int i = 0; i < N; i++) { fftbuf[2 * i] = x[i] * win[w][i]; fftbuf[2 * i + 1] = 0; }
  uint32_t t1 = micros();
  fftComplejo(fftbuf);
  uint32_t t2 = micros();
  float esc = 2.0f / cg[w];              // corrige ganancia de la ventana y el lado negativo
  for (int k = 0; k < NBINS; k++) {
    float re = fftbuf[2 * k], im = fftbuf[2 * k + 1];
    out[k] = sqrtf(re * re + im * im) * esc;
  }
  out[0] *= 0.5f; out[NBINS - 1] *= 0.5f;
  uint32_t t3 = micros();
  tVent = t1 - t0; tFft = t2 - t1; tMag = t3 - t2;
}

// ============================================================
//  Deteccion de nota (pico + interpolacion parabolica en dB)
// ============================================================
bool detectarPico(const float *m, float &f, float &a) {
  int k0 = (int)ceilf(60.0f / DF), k1 = (int)(4000.0f / DF), k = k0;
  for (int i = k0; i <= k1; i++) if (m[i] > m[k]) k = i;
  if (m[k] < UMBRAL_NOTA || k <= 0 || k >= NBINS - 1) return false;
  float al = 20 * log10f(m[k - 1] + 1e-9f), b = 20 * log10f(m[k] + 1e-9f), c = 20 * log10f(m[k + 1] + 1e-9f);
  float den = al - 2 * b + c;
  float d = (den != 0) ? 0.5f * (al - c) / den : 0;
  d = constrain(d, -0.5f, 0.5f);
  f = (k + d) * DF; a = m[k];
  return true;
}

void nombreNota(float f, char *s, float &cents) {
  const char *nm[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
  float midi = 69.0f + 12.0f * log2f(f / 440.0f);
  int n = (int)roundf(midi);
  cents = 100.0f * (midi - n);
  snprintf(s, 8, "%s%d", nm[((n % 12) + 12) % 12], n / 12 - 1);
}

// Prueba con entradas conocidas (digital): error de frecuencia por ventana
void autoprueba() {
  const float fr[] = {82.41f, 110.0f, 196.0f, 261.63f, 440.0f, 523.25f, 1000.0f, 1760.0f};
  static float x[N], m[NBINS];
  Serial.println("AUTOPRUEBA (seno sintetico, amplitud 0.5)");
  Serial.println("f_real_Hz,ventana,f_est_Hz,error_Hz,error_cents,nota");
  for (float f0 : fr) {
    for (int w = 0; w < 3; w++) {
      for (int i = 0; i < N; i++) x[i] = 0.5f * (float)sin(2.0 * PI * (double)f0 * i / FS);
      calcularEspectro(x, w, m);
      float f, a;
      if (!detectarPico(m, f, a)) { Serial.printf("%.2f,%s,sin pico\n", f0, VNOM[w]); continue; }
      char nom[8]; float cents; nombreNota(f, nom, cents);
      Serial.printf("%.2f,%s,%.2f,%.2f,%.1f,%s\n", f0, VNOM[w], f, f - f0, 1200.0f * log2f(f / f0), nom);
    }
  }
}

// ============================================================
//  Salidas
// ============================================================
void printArr(const char *tag, const float *v, int n) {
  Serial.print(tag);
  char b[24];
  for (int i = 0; i < n; i++) { int l = snprintf(b, sizeof b, "%.9g,", v[i]); Serial.write((uint8_t *)b, l); }
  Serial.println();
}

void volcarCuadro() {                    // mismo cuadro con las 3 ventanas -> Python valida y compara
  static float m[NBINS];
  Serial.printf("V,%u,%d\n", (unsigned)FS, N);
  printArr("X,", xbuf, N);
  for (int w = 0; w < 3; w++) {
    calcularEspectro(xbuf, w, m);
    char tag[24]; snprintf(tag, sizeof tag, "R,%s,", VNOM[w]);
    printArr(tag, m, NBINS);
  }
}

void cfg() { Serial.printf("#CFG,%u,%d,%d,%s\n", (unsigned)FS, N, HOP, VNOM[ventana]); }

void ayuda() {
  Serial.printf("ETAPA 2 | Fs=%u Hz  N=%d  df=%.3f Hz  hop=%d  FFT=%s\n", (unsigned)FS, N, DF, HOP,
                usaDsp ? "esp-dsp" : "manual");
  Serial.println("Fuente m/t/c | Ventana 1/2/3 | Salida p/s/n/b | v volcado | a autoprueba | f FFT dsp/manual");
}

void atenderSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'm': fuente = 0; break;
      case 't': fuente = 1; break;
      case 'c': fuente = 2; break;
      case '1': ventana = 0; cfg(); break;
      case '2': ventana = 1; cfg(); break;
      case '3': ventana = 2; cfg(); break;
      case 'p': modo = M_PLOT; break;
      case 's': modo = M_CSV; cfg(); break;
      case 'n': modo = M_NOTA; break;
      case 'b': modo = M_BENCH; break;
      case 'v': pedirVolcado = true; break;
      case 'a': modo = M_BENCH; autoprueba(); break;
      case 'f': usaDsp = HAY_ESPDSP ? !usaDsp : false; Serial.println(usaDsp ? "FFT: esp-dsp" : "FFT: manual"); break;
      case '?': ayuda(); break;
    }
  }
}

// ============================================================
void setup() {
  Serial.begin(921600);
  delay(1000);
  iniciarVentanas();
#if HAY_ESPDSP
  if (dsps_fft2r_init_fc32(NULL, N) != ESP_OK) { Serial.println("ERROR init esp-dsp, uso FFT manual"); usaDsp = false; }
#endif
  i2sMic.setPins(MIC_BCLK, MIC_WS, -1, MIC_SD, -1);
  if (!i2sMic.begin(I2S_MODE_STD, FS, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.println("ERROR: I2S microfono");
  cola = xQueueCreate(POOL - 2, sizeof(int));
  xTaskCreatePinnedToCore(tareaAudio, "audio", 6144, NULL, 2, NULL, 0);
  ayuda();
}

void loop() {
  static uint32_t sVent = 0, sFft = 0, sMag = 0, sTot = 0, nAcum = 0, tLote = millis();
  atenderSerial();
  int idx;
  if (xQueueReceive(cola, &idx, pdMS_TO_TICKS(200)) != pdTRUE) return;
  uint32_t tIni = micros();

  // STFT: desplaza HOP muestras y agrega el bloque nuevo (solapamiento N-HOP)
  memmove(xbuf, xbuf + HOP, (N - HOP) * sizeof(float));
  for (int i = 0; i < HOP; i++) xbuf[N - HOP + i] = pool[idx][i] * (1.0f / 32768.0f);
  calcularEspectro(xbuf, ventana, mag);
  nCuadro++;

  if (modo == M_PLOT && (nCuadro % 2 == 0)) {          // una magnitud por linea: x = bin, y = amplitud
    int n = 0;
    for (int k = 0; k < PLOT_BINS; k++) n += snprintf(linea + n, sizeof(linea) - n, "%.4f\n", mag[k]);
    Serial.write((uint8_t *)linea, n);
  } else if (modo == M_CSV) {                           // cuadro completo en dBFS enteros
    int n = snprintf(linea, sizeof(linea), "F,%lu,%lu", (unsigned long)nCuadro, (unsigned long)millis());
    for (int k = 0; k < NBINS; k++) {
      int db = (int)lroundf(20.0f * log10f(fmaxf(mag[k], 1e-5f)));
      n += snprintf(linea + n, sizeof(linea) - n, ",%d", max(-100, db));
    }
    linea[n++] = '\n';
    Serial.write((uint8_t *)linea, n);
  } else if (modo == M_NOTA && (nCuadro % 4 == 0)) {
    float f, a;
    if (detectarPico(mag, f, a)) {
      char nom[8]; float cents; nombreNota(f, nom, cents);
      Serial.printf("Nota %-4s f=%.1f Hz (%+.0f cents)  nivel=%.1f dBFS\n", nom, f, cents, 20 * log10f(a));
    } else Serial.println("---");
  }

  if (pedirVolcado) { pedirVolcado = false; volcarCuadro(); }

  // Estadisticas de desempeno
  sVent += tVent; sFft += tFft; sMag += tMag; sTot += micros() - tIni; nAcum++;
  if (nAcum == 200) {
    if (modo == M_BENCH) {
      float v = sVent / 200e3f, f = sFft / 200e3f, m = sMag / 200e3f, t = sTot / 200e3f;
      float fpsReal = 200000.0f / (millis() - tLote);
      Serial.printf("BENCH,%s,N=%d,Fs=%u | ventaneo %.3f ms | FFT %.3f ms | magnitud %.3f ms | cuadro %.3f ms | "
                    "fps max %.0f | fps real %.2f | overruns %lu\n",
                    usaDsp ? "esp-dsp" : "manual", N, (unsigned)FS, v, f, m, t, 1000.0f / t, fpsReal,
                    (unsigned long)overruns);
    }
    sVent = sFft = sMag = sTot = nAcum = 0; tLote = millis();
  }
}
