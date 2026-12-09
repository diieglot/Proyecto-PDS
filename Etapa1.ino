// ESP32-S3 + INMP441 + MAX98357A + ADS1115
// Ciclo: pitido -> GRABA 5 s -> pitido -> REPRODUCE 5 s -> pausa -> repite
// El potenciómetro (ADS1115, canal A0) controla el volumen de reproducción.
// Requiere: esp32 by Espressif >= 3.0, librería Adafruit ADS1X15 (con BusIO)

#include <ESP_I2S.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>

// ---------- Pines ----------
#define MIC_BCLK 4    // INMP441 SCK
#define MIC_WS   5    // INMP441 WS
#define MIC_SD   6    // INMP441 SD

#define SPK_DIN  7    // MAX98357A DIN
#define SPK_BCLK 15   // MAX98357A BCLK
#define SPK_LRC  16   // MAX98357A LRC

#define I2C_SDA  17   // ADS1115 SDA
#define I2C_SCL  18   // ADS1115 SCL

// ---------- Parámetros ----------
const uint32_t FS        = 44100;          // frecuencia de muestreo (Nyquist = 8 kHz)
const int      SEGUNDOS  = 5;              // duración de la grabación
const size_t   NSAMP     = (size_t)FS * SEGUNDOS;   // 80000 muestras = 160 KB
const int      BLOCK     = 128;            // muestras por bloque (8 ms)
const float    GANANCIA_MAX = 4.0f;        // ganancia de reproducción con el pot al máximo
const int      DESCARTAR = 12;             // bloques iniciales a descartar (arranque del mic)

I2SClass i2sMic;
I2SClass i2sSpk;
Adafruit_ADS1115 ads;

int16_t *rec = nullptr;                    // buffer de grabación
int32_t  inBuf[BLOCK];
int16_t  outBuf[BLOCK * 2];                // estéreo (L = R)

volatile float potVol = 0.5f;              // 0..1 (valor fijo si no hay ADS1115)
bool adsOK = false;

// ---------- Tarea que lee el potenciómetro (núcleo 0) ----------
void adcTask(void *pv) {
  const float FULL = 26400.0f;             // ~3.3 V con GAIN_ONE
  for (;;) {
    int16_t a0 = ads.readADC_SingleEnded(0);
    potVol = constrain(a0 / FULL, 0.0f, 1.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------- GRABAR ----------
void grabar() {
  Serial.println(">>> GRABANDO 30 s... habla ahora");
  size_t pos = 0;
  float dcX = 0, dcY = 0;
  int16_t pico = 0;

  // Descarta datos iniciales (el INMP441 tarda unos ms en estabilizarse)
  for (int k = 0; k < DESCARTAR; k++) i2sMic.readBytes((char *)inBuf, sizeof(inBuf));

  while (pos < NSAMP) {
    size_t bytes = i2sMic.readBytes((char *)inBuf, sizeof(inBuf));
    int n = bytes / 4;
    for (int i = 0; i < n && pos < NSAMP; i++) {
      // 24 bits útiles en un dato de 32: >>14 deja ganancia x4 respecto a 16 bits
      float x = (float)(inBuf[i] >> 14);
      float y = x - dcX + 0.995f * dcY;     // quita DC
      dcX = x; dcY = y;
      y = constrain(y, -32767.0f, 32767.0f);
      int16_t s = (int16_t)y;
      if (abs(s) > pico) pico = abs(s);
      rec[pos++] = s;
    }
  }
  Serial.printf("Grabacion lista. Nivel pico: %d / 32767\n", pico);
  if (pico < 200) Serial.println("AVISO: casi no hay senal. Revisa el microfono (L/R a GND, SCK/WS/SD).");
}

// ---------- REPRODUCIR ----------
void reproducir() {
  Serial.println(">>> REPRODUCIENDO...");
  float gainSuave = potVol * potVol * GANANCIA_MAX;
  size_t pos = 0;

  while (pos < NSAMP) {
    float gObjetivo = potVol * potVol * GANANCIA_MAX;
    int n = min((size_t)BLOCK, NSAMP - pos);
    for (int i = 0; i < n; i++) {
      gainSuave += 0.01f * (gObjetivo - gainSuave);
      float y = rec[pos + i] * gainSuave;
      y = constrain(y, -32000.0f, 32000.0f);   // limitador
      int16_t s = (int16_t)y;
      outBuf[2 * i] = outBuf[2 * i + 1] = s;
    }
    i2sSpk.write((uint8_t *)outBuf, n * 2 * sizeof(int16_t));
    pos += n;
  }
  Serial.println("Reproduccion terminada.");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Memoria para la grabación: PSRAM si existe, si no RAM interna
  rec = (int16_t *)ps_malloc(NSAMP * sizeof(int16_t));
  if (!rec) rec = (int16_t *)malloc(NSAMP * sizeof(int16_t));
  if (!rec) {
    Serial.println("ERROR: sin memoria para la grabacion");
    while (true) delay(1000);
  }

  // I2C + ADS1115 (SDA = GPIO17, SCL = GPIO18)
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

  Serial.println("Listo. Prueba de parlante: pitido...");
  delay(1500);
}

void loop() {
  grabar();
  reproducir();
  delay(2000);                            // pausa antes de repetir
}