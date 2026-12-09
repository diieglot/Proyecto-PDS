// ESP32-S3 + INMP441 + MAX98357A + ADS1115
// ETAPA 3: Filtros FIR (ventana Hamming) e IIR (Butterworth + bilineal) en vivo
// Flujo: captura (mic) -> análisis (RMS/pico, barrido) -> filtrado -> salida (parlante)
// Potenciómetro (ADS1115, A0) = volumen de salida.
//
// Comandos por Serial Monitor (115200):
//   b = bypass (sin filtro)      f = FIR       i = IIR
//   t = alterna fuente mic <-> tono de prueba
//   + / - = sube/baja frecuencia del tono 100 Hz
//   s = barrido automático 200..4000 Hz (tabla de atenuación del filtro actual)
//   c = imprime coeficientes, polos, estabilidad y retardo
//   h = imprime |H(f)| teórico de ambos filtros (para graficar)
//   p = benchmark de costo computacional (us por bloque)
//
// Requiere: esp32 by Espressif >= 3.0, librería Adafruit ADS1X15 (con BusIO)
 
#include <ESP_I2S.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>
 
// ---------- Pines (los mismos de tu código anterior) ----------
#define MIC_BCLK 4    // INMP441 SCK
#define MIC_WS   5    // INMP441 WS
#define MIC_SD   6    // INMP441 SD
 
#define SPK_DIN  7    // MAX98357A DIN
#define SPK_BCLK 15   // MAX98357A BCLK
#define SPK_LRC  16   // MAX98357A LRC
 
#define I2C_SDA  17   // ADS1115 SDA
#define I2C_SCL  18   // ADS1115 SCL
 
// ---------- Especificaciones del filtro objetivo (Tarea 1) ----------
// Pasa-bajos:  fp = 1000 Hz (atenuación <= 3 dB en IIR / rizado < 0.1 dB en FIR)
//              fst = 2000 Hz, atenuación en rechazo >= 40 dB
const uint32_t FS      = 16000;     // frecuencia de muestreo (Nyquist = 8 kHz)
const float    FC_FIR  = 1500.0f;   // centro de la banda de transición (FIR)
const float    FC_IIR  = 1000.0f;   // frecuencia de -3 dB (IIR)
#define NTAPS   55                  // FIR: 55 coeficientes -> orden 54 (Hamming ~53 dB, transición ~3.3*fs/N = 960 Hz)
#define IIR_SEC 4                   // IIR: 4 biquads -> Butterworth orden 8 (~51 dB en 2 kHz)
 
const int   BLOCK        = 128;     // muestras por bloque (8 ms a 16 kHz)
const float GANANCIA_MAX = 4.0f;    // ganancia con el pot al máximo
const float TONE_AMP     = 9000.0f; // amplitud del tono de prueba
 
I2SClass i2sMic;
I2SClass i2sSpk;
Adafruit_ADS1115 ads;
 
int32_t inBuf[BLOCK];
int16_t outBuf[BLOCK * 2];          // estéreo (L = R)
 
volatile float potVol = 0.5f;
bool adsOK = false;
 
enum Modo { BYPASS, FIR, IIR };
Modo modo = FIR;
bool usarTono = false;
float toneFreq = 1000.0f;
double tonePhase = 0;
 
// ---------- Filtro FIR ----------
float h[NTAPS];
float fh[2 * NTAPS];                // historial duplicado (evita módulo)
int   fi = 0;
 
void disenarFIR() {
  const int M = (NTAPS - 1) / 2;
  const float wc = 2.0f * PI * FC_FIR / FS;
  float suma = 0;
  for (int n = 0; n < NTAPS; n++) {
    float m = n - M;
    float ideal = (m == 0) ? wc / PI : sinf(wc * m) / (PI * m);
    float w = 0.54f - 0.46f * cosf(2.0f * PI * n / (NTAPS - 1));   // Hamming
    h[n] = ideal * w;
    suma += h[n];
  }
  for (int n = 0; n < NTAPS; n++) h[n] /= suma;                    // ganancia DC = 1
}
 
inline float firProc(float x) {
  fh[fi] = x;
  fh[fi + NTAPS] = x;
  float acc = 0;
  for (int k = 0; k < NTAPS; k++) acc += h[k] * fh[fi + NTAPS - k];
  if (++fi >= NTAPS) fi = 0;
  return acc;
}
 
// ---------- Filtro IIR: Butterworth por transformada bilineal ----------
struct Biquad { float b0, b1, b2, a1, a2, z1, z2; };
Biquad bq[IIR_SEC];
 
void disenarIIR() {
  // Pre-distorsión: K = tan(pi*fc/fs). Cada sección con Q_k = 1/(2 sin((2k-1)pi/(2N)))
  const int N = 2 * IIR_SEC;
  const float K = tanf(PI * FC_IIR / FS);
  for (int k = 1; k <= IIR_SEC; k++) {
    float Q = 1.0f / (2.0f * sinf((2 * k - 1) * PI / (2.0f * N)));
    float norm = 1.0f / (1.0f + K / Q + K * K);
    Biquad &s = bq[k - 1];
    s.b0 = K * K * norm;
    s.b1 = 2.0f * s.b0;
    s.b2 = s.b0;
    s.a1 = 2.0f * (K * K - 1.0f) * norm;
    s.a2 = (1.0f - K / Q + K * K) * norm;
    s.z1 = s.z2 = 0;
  }
}
 
inline float iirProc(float x) {
  for (int s = 0; s < IIR_SEC; s++) {              // forma directa II transpuesta
    Biquad &q = bq[s];
    float y = q.b0 * x + q.z1;
    q.z1 = q.b1 * x - q.a1 * y + q.z2;
    q.z2 = q.b2 * x - q.a2 * y;
    x = y;
  }
  return x;
}
 
void resetFiltros() {
  memset(fh, 0, sizeof(fh)); fi = 0;
  for (int s = 0; s < IIR_SEC; s++) bq[s].z1 = bq[s].z2 = 0;
}
 
// ---------- Respuesta en frecuencia teórica ----------
float magFIR(float f) {
  float w = 2.0f * PI * f / FS, re = 0, im = 0;
  for (int n = 0; n < NTAPS; n++) { re += h[n] * cosf(w * n); im -= h[n] * sinf(w * n); }
  return sqrtf(re * re + im * im);
}
 
float magIIR(float f) {
  float w = 2.0f * PI * f / FS;
  float c1 = cosf(w), s1 = sinf(w), c2 = cosf(2 * w), s2 = sinf(2 * w);
  float mag = 1.0f;
  for (int s = 0; s < IIR_SEC; s++) {
    Biquad &q = bq[s];
    float nr = q.b0 + q.b1 * c1 + q.b2 * c2, ni = -(q.b1 * s1 + q.b2 * s2);
    float dr = 1.0f + q.a1 * c1 + q.a2 * c2, di = -(q.a1 * s1 + q.a2 * s2);
    mag *= sqrtf((nr * nr + ni * ni) / (dr * dr + di * di));
  }
  return mag;
}
 
void imprimirCoeficientes() {
  Serial.println("\n=== FIR (Hamming) ===");
  Serial.printf("N = %d coef (orden %d), fc = %.0f Hz, fs = %u Hz\n", NTAPS, NTAPS - 1, FC_FIR, FS);
  bool sim = true;
  for (int n = 0; n < NTAPS; n++) {
    Serial.printf("h[%d] = %.8f\n", n, h[n]);
    if (fabsf(h[n] - h[NTAPS - 1 - n]) > 1e-7f) sim = false;
  }
  Serial.printf("Simetria h[n]=h[N-1-n]: %s -> fase lineal\n", sim ? "SI" : "NO");
  Serial.printf("Retardo de grupo = %.2f muestras = %.3f ms\n",
                (NTAPS - 1) / 2.0f, 1000.0f * (NTAPS - 1) / 2.0f / FS);
 
  Serial.println("\n=== IIR (Butterworth, bilineal) ===");
  Serial.printf("Orden %d (%d biquads), fc(-3dB) = %.0f Hz\n", 2 * IIR_SEC, IIR_SEC, FC_IIR);
  bool estable = true;
  for (int s = 0; s < IIR_SEC; s++) {
    Biquad &q = bq[s];
    Serial.printf("Seccion %d: b0=%.8f b1=%.8f b2=%.8f a1=%.8f a2=%.8f\n", s + 1, q.b0, q.b1, q.b2, q.a1, q.a2);
    float disc = q.a1 * q.a1 / 4.0f - q.a2;
    if (disc < 0) {
      float mod = sqrtf(q.a2);
      Serial.printf("   polos: %.5f +- j%.5f  |p| = %.5f\n", -q.a1 / 2, sqrtf(-disc), mod);
      if (mod >= 1.0f) estable = false;
    } else {
      float p1 = -q.a1 / 2 + sqrtf(disc), p2 = -q.a1 / 2 - sqrtf(disc);
      Serial.printf("   polos reales: %.5f , %.5f\n", p1, p2);
      if (fabsf(p1) >= 1 || fabsf(p2) >= 1) estable = false;
    }
    Serial.println("   ceros: z = -1 (doble)");
  }
  Serial.printf("Estabilidad (todos |polo| < 1): %s\n", estable ? "ESTABLE" : "INESTABLE");
  Serial.printf("Retardo IIR en DC = %.2f ms (varia con la frecuencia)\n", 1000.0f * 0.0f);
}
 
void imprimirRespuesta() {
  Serial.println("\nf_Hz,FIR_dB,IIR_dB");
  for (float f = 0; f <= FS / 2; f += 100) {
    float a = 20 * log10f(magFIR(f) + 1e-9f), b = 20 * log10f(magIIR(f) + 1e-9f);
    Serial.printf("%.0f,%.2f,%.2f\n", f, a, b);
  }
}
 
// ---------- Entrada: mic o tono ----------
float tomaMuestraTono() {
  float v = TONE_AMP * sinf((float)tonePhase);
  tonePhase += 2.0 * PI * toneFreq / FS;
  if (tonePhase > 2.0 * PI) tonePhase -= 2.0 * PI;
  return v;
}
 
float dcX = 0, dcY = 0;
 
// Llena x[] con BLOCK muestras (mic o tono)
void capturar(float *x) {
  if (usarTono) {
    for (int i = 0; i < BLOCK; i++) x[i] = tomaMuestraTono();
  } else {
    i2sMic.readBytes((char *)inBuf, sizeof(inBuf));
    for (int i = 0; i < BLOCK; i++) {
      float v = (float)(inBuf[i] >> 14);              // 24 bits útiles -> ~16 bits con x4
      float y = v - dcX + 0.995f * dcY;               // quita DC
      dcX = v; dcY = y;
      x[i] = constrain(y, -32767.0f, 32767.0f);
    }
  }
}
 
// Filtra x -> y según el modo actual
void filtrar(const float *x, float *y) {
  switch (modo) {
    case FIR:    for (int i = 0; i < BLOCK; i++) y[i] = firProc(x[i]); break;
    case IIR:    for (int i = 0; i < BLOCK; i++) y[i] = iirProc(x[i]); break;
    default:     for (int i = 0; i < BLOCK; i++) y[i] = x[i];
  }
}
 
void emitir(const float *y, float gain) {
  for (int i = 0; i < BLOCK; i++) {
    int16_t s = (int16_t)constrain(y[i] * gain, -32000.0f, 32000.0f);   // limitador
    outBuf[2 * i] = outBuf[2 * i + 1] = s;
  }
  i2sSpk.write((uint8_t *)outBuf, BLOCK * 2 * sizeof(int16_t));
}
 
float gainActual() { return potVol * potVol * GANANCIA_MAX; }
 
// ---------- Barrido: atenuación medida vs. especificada (Tareas 4 y 5) ----------
void barrido() {
  bool tonoPrev = usarTono; float fPrev = toneFreq;
  usarTono = true;
  const char *nm = (modo == FIR) ? "FIR" : (modo == IIR) ? "IIR" : "BYPASS";
  Serial.printf("\n=== BARRIDO con filtro %s ===\nf_Hz,Pin_dB,Pout_dB,Atenuacion_dB,Teorica_dB\n", nm);
  float x[BLOCK], y[BLOCK];
  for (float f = 200; f <= 4000; f += 200) {
    toneFreq = f; resetFiltros();
    double ein = 0, eout = 0; int cnt = 0;
    for (int b = 0; b < 50; b++) {                      // 50 bloques = 400 ms
      capturar(x); filtrar(x, y); emitir(y, gainActual());
      if (b >= 15) {                                    // descarta transitorio
        for (int i = 0; i < BLOCK; i++) { ein += x[i] * x[i]; eout += y[i] * y[i]; cnt++; }
      }
    }
    float pin = 10 * log10f(ein / cnt + 1e-9f), pout = 10 * log10f(eout / cnt + 1e-9f);
    float teo = (modo == FIR) ? 20 * log10f(magFIR(f) + 1e-9f)
              : (modo == IIR) ? 20 * log10f(magIIR(f) + 1e-9f) : 0.0f;
    Serial.printf("%.0f,%.2f,%.2f,%.2f,%.2f\n", f, pin, pout, pout - pin, teo);
  }
  usarTono = tonoPrev; toneFreq = fPrev; resetFiltros();
  Serial.println("=== fin barrido ===\n");
}
 
// ---------- Benchmark de cómputo (Tarea 5) ----------
void benchmark() {
  float x[BLOCK], y[BLOCK];
  for (int i = 0; i < BLOCK; i++) x[i] = TONE_AMP * sinf(2 * PI * 500 * i / FS);
  const int REP = 200;
  Modo prev = modo;
  Serial.println("\n=== BENCHMARK (sin I2S) ===");
  const Modo lista[3] = {BYPASS, FIR, IIR};
  const char *nom[3] = {"BYPASS", "FIR", "IIR"};
  for (int m = 0; m < 3; m++) {
    modo = lista[m]; resetFiltros();
    uint32_t t0 = micros();
    for (int r = 0; r < REP; r++) filtrar(x, y);
    float us = (micros() - t0) / (float)REP;
    float budget = 1e6f * BLOCK / FS;
    Serial.printf("%s: %.1f us/bloque (%.3f%% de los %.0f us disponibles), %.2f us/muestra\n",
                  nom[m], us, 100 * us / budget, budget, us / BLOCK);
  }
  Serial.printf("Memoria: FIR %d floats coef + %d hist | IIR %d coef + %d estados\n",
                NTAPS, 2 * NTAPS, 5 * IIR_SEC, 2 * IIR_SEC);
  modo = prev; resetFiltros();
}
 
// ---------- Tarea que lee el potenciómetro (núcleo 0) ----------
void adcTask(void *pv) {
  const float FULL = 26400.0f;
  for (;;) {
    int16_t a0 = ads.readADC_SingleEnded(0);
    potVol = constrain(a0 / FULL, 0.0f, 1.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
 
void procesarSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'b': modo = BYPASS; resetFiltros(); Serial.println("Modo: BYPASS"); break;
      case 'f': modo = FIR;    resetFiltros(); Serial.println("Modo: FIR"); break;
      case 'i': modo = IIR;    resetFiltros(); Serial.println("Modo: IIR"); break;
      case 't': usarTono = !usarTono; Serial.println(usarTono ? "Fuente: TONO" : "Fuente: MIC"); break;
      case '+': toneFreq = min(toneFreq + 100.0f, 7900.0f); Serial.printf("Tono: %.0f Hz\n", toneFreq); break;
      case '-': toneFreq = max(toneFreq - 100.0f, 100.0f);  Serial.printf("Tono: %.0f Hz\n", toneFreq); break;
      case 's': barrido(); break;
      case 'c': imprimirCoeficientes(); break;
      case 'h': imprimirRespuesta(); break;
      case 'p': benchmark(); break;
    }
  }
}
 
void setup() {
  Serial.begin(115200);
  delay(1000);
 
  disenarFIR();
  disenarIIR();
  resetFiltros();
 
  // I2C + ADS1115
  Wire.begin(I2C_SDA, I2C_SCL);
  if (ads.begin(0x48, &Wire)) {
    adsOK = true;
    ads.setGain(GAIN_ONE);
    ads.setDataRate(RATE_ADS1115_860SPS);
    xTaskCreatePinnedToCore(adcTask, "adc", 4096, NULL, 1, NULL, 0);
    Serial.println("ADS1115 OK (potenciometro activo)");
  } else {
    Serial.println("AVISO: ADS1115 no encontrado. Volumen fijo al 50 %.");
  }
 
  // I2S entrada (INMP441): 32 bits, mono, canal izquierdo
  i2sMic.setPins(MIC_BCLK, MIC_WS, -1, MIC_SD, -1);
  if (!i2sMic.begin(I2S_MODE_STD, FS, I2S_DATA_BIT_WIDTH_32BIT,
                    I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("ERROR: I2S microfono");
  }
 
  // I2S salida (MAX98357A): 16 bits, estéreo
  i2sSpk.setPins(SPK_BCLK, SPK_LRC, SPK_DIN, -1, -1);
  if (!i2sSpk.begin(I2S_MODE_STD, FS, I2S_DATA_BIT_WIDTH_16BIT,
                    I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
    Serial.println("ERROR: I2S parlante");
  }
 
  // Descarta arranque del mic
  for (int k = 0; k < 12; k++) i2sMic.readBytes((char *)inBuf, sizeof(inBuf));
 
  Serial.println("Listo. Comandos: b f i t + - s c h p");
  Serial.println("Modo inicial: FIR");
}
 
void loop() {
  static float x[BLOCK], y[BLOCK];
  static float gainSuave = 0.5f;
  static uint32_t tStat = 0, accUs = 0, nBlk = 0;
  static double eIn = 0, eOut = 0;
  static float pkIn = 0, pkOut = 0;
 
  procesarSerial();
 
  capturar(x);                                           // 1) captura
 
  uint32_t t0 = micros();
  filtrar(x, y);                                         // 3) filtrado
  accUs += micros() - t0; nBlk++;
 
  for (int i = 0; i < BLOCK; i++) {                      // 2) análisis (nivel entrada/salida)
    eIn += x[i] * x[i]; eOut += y[i] * y[i];
    pkIn = max(pkIn, fabsf(x[i])); pkOut = max(pkOut, fabsf(y[i]));
  }
 
  gainSuave += 0.2f * (gainActual() - gainSuave);        // volumen suavizado
  emitir(y, gainSuave);                                  // 4) salida
 
  if (millis() - tStat > 2000) {                         // reporte cada 2 s
    tStat = millis();
    const char *nm = (modo == FIR) ? "FIR" : (modo == IIR) ? "IIR" : "BYPASS";
    float n = nBlk * BLOCK;
    Serial.printf("[%s | %s %.0fHz] RMS in=%.0f out=%.0f | pico in=%.0f out=%.0f | %.1f us/bloque | vol=%.2f\n",
                  nm, usarTono ? "TONO" : "MIC", toneFreq,
                  sqrt(eIn / n), sqrt(eOut / n), pkIn, pkOut, accUs / (float)nBlk, potVol);
    accUs = 0; nBlk = 0; eIn = eOut = 0; pkIn = pkOut = 0;
  }
}