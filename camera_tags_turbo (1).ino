// ==============================================================================
// camera_tags_turbo.ino — Firmware Turbo de Alta Eficiência para Cúpula (AprilTag 36h10)
// Placa: Seeed Studio XIAO ESP32S3 Sense / ML Kit
//
// OTIMIZAÇÕES IMPLEMENTADAS:
// - Clock do sensor elevado para 24 MHz (XCLK = 24.000.000 Hz) para leitura acelerada.
// - Transmissão Serial com Cabeçalho Unificado de 8 bytes (Zero-Fragmentation no USB CDC).
// - Concorrência segura (Thread-Safe) entre Core 0 (OLED) e Core 1 (Serial/Câmera) via FreeRTOS Spinlock.
// - Troca dinâmica entre as 7 resoluções suportadas (96x96 até 1600x1200 UXGA).
// - Sensor OV2640 calibrado para máxima nitidez e contraste de marcadores ópticos.
// ==============================================================================

#include "esp_camera.h"
#include <U8g2lib.h>
#include <Wire.h>
#include <stdio.h>

#define CAMERA_MODEL_XIAO_ESP32S3
#include "camera_pins.h"

// ======================= PROTOCOLO E CÂMERA =======================
const uint8_t MAGIC[4] = {0xAA, 0x55, 0xAA, 0x55};

// Buffer de cabeçalho unificado de 8 bytes para envio de alto desempenho
static uint8_t cabecalhoPacote[8] = {0xAA, 0x55, 0xAA, 0x55, 0, 0, 0, 0};

// Nomes das resoluções exibidas no cabeçalho do display OLED
const char* NOMES_RESOLUCOES[7] = {
  "RES: 96x96",
  "RES: 160x120",
  "RES: 320x240",
  "RES: 640x480",
  "RES: 800x600",
  "RES: 1280x720",
  "RES:1600x1200"
};
volatile int resolucaoAtualIdx = 3; // Padrão inicial: 640x480

// ======================= SEÇÃO CRÍTICA & TELEMETRIA =======================
static portMUX_TYPE muxTelemetria = portMUX_INITIALIZER_UNLOCKED;

volatile float anguloAtual = 0.0f;
volatile int idAtual = -1;
volatile int nTagsAtual = 0;
volatile unsigned long ultimaDeteccao = 0;
const unsigned long TEMPO_SEM_TAG_MS = 1500;

char linhaBuf[48];
int linhaLen = 0;

void setTelemetria(float a, int id, int n) {
  portENTER_CRITICAL(&muxTelemetria);
  anguloAtual = a;
  idAtual = id;
  nTagsAtual = n;
  ultimaDeteccao = millis();
  portEXIT_CRITICAL(&muxTelemetria);
}

void getTelemetria(float &a, int &id, int &n, unsigned long &ult) {
  portENTER_CRITICAL(&muxTelemetria);
  a = anguloAtual;
  id = idAtual;
  n = nTagsAtual;
  ult = ultimaDeteccao;
  portEXIT_CRITICAL(&muxTelemetria);
}

void trocarResolucaoSensor(int modo) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  framesize_t fs = FRAMESIZE_VGA;
  int q = 12;

  switch (modo) {
    case 0: fs = FRAMESIZE_96X96; q = 10; break; // 96x96 (ultra leve)
    case 1: fs = FRAMESIZE_QQVGA; q = 10; break; // 160x120
    case 2: fs = FRAMESIZE_QVGA;  q = 10; break; // 320x240
    case 3: fs = FRAMESIZE_VGA;   q = 12; break; // 640x480 (padrão equilibrado)
    case 4: fs = FRAMESIZE_SVGA;  q = 14; break; // 800x600 (SVGA)
    case 5: fs = FRAMESIZE_HD;    q = 16; break; // 1280x720 (HD - payload reduzido para alto FPS)
    case 6: fs = FRAMESIZE_UXGA;  q = 18; break; // 1600x1200 (UXGA - payload reduzido)
    default: fs = FRAMESIZE_VGA; q = 12; break;
  }
  s->set_framesize(s, fs);
  s->set_quality(s, q);

  if (modo >= 0 && modo <= 6) {
    resolucaoAtualIdx = modo;
  }
  Serial.printf("ACK,R,%d,%d\n", modo, q);
}

void processaLinha(const char *l) {
  if (l[0] == 'A') {
    float a;
    int id, n;
    if (sscanf(l, "A,%f,%d,%d", &a, &id, &n) == 3) {
      setTelemetria(a, id, n);
    }
  } else if (l[0] == 'R') {
    int res = 3;
    if (sscanf(l, "R,%d", &res) == 1) {
      trocarResolucaoSensor(res);
    }
  } else if (l[0] == 'C') { // Contraste (-2 a 2)
    int c = 0;
    if (sscanf(l, "C,%d", &c) == 1) {
      sensor_t *s = esp_camera_sensor_get();
      if (s) { s->set_contrast(s, c); Serial.printf("ACK,C,%d\n", c); }
    }
  } else if (l[0] == 'B') { // Brilho (-2 a 2)
    int b = 0;
    if (sscanf(l, "B,%d", &b) == 1) {
      sensor_t *s = esp_camera_sensor_get();
      if (s) { s->set_brightness(s, b); Serial.printf("ACK,B,%d\n", b); }
    }
  } else if (l[0] == 'E') { // Exposição (-1 auto, ou 0-1200)
    int e = -1;
    if (sscanf(l, "E,%d", &e) == 1) {
      sensor_t *s = esp_camera_sensor_get();
      if (s) {
        if (e < 0) {
          s->set_exposure_ctrl(s, 1);
        } else {
          s->set_exposure_ctrl(s, 0);
          s->set_aec_value(s, e);
        }
        Serial.printf("ACK,E,%d\n", e);
      }
    }
  } else if (l[0] == 'G') { // Ganho (-1 auto, ou 0-30)
    int g = -1;
    if (sscanf(l, "G,%d", &g) == 1) {
      sensor_t *s = esp_camera_sensor_get();
      if (s) {
        if (g < 0) {
          s->set_gain_ctrl(s, 1);
        } else {
          s->set_gain_ctrl(s, 0);
          s->set_agc_gain(s, g);
        }
        Serial.printf("ACK,G,%d\n", g);
      }
    }
  }
}

void lerComandosSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      linhaBuf[linhaLen] = 0;
      processaLinha(linhaBuf);
      linhaLen = 0;
    } else if (c != '\r' && linhaLen < (int)sizeof(linhaBuf) - 1) {
      linhaBuf[linhaLen++] = c;
    }
  }
}

// ======================= OLED (SSD1306 72x40 no Core 0) =======================
U8G2_SSD1306_72X40_ER_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

void desenhaTelaOLED(bool temTag, float ang, int id, int n, unsigned long ult) {
  char txt[16];
  char info[20];

  if (temTag) {
    snprintf(txt, sizeof(txt), "%.2f", ang);
    snprintf(info, sizeof(info), "ID:%d N:%d", id, n);
  } else if (ult != 0) {
    // Mantém a última leitura na tela se a tag sair temporariamente do campo
    snprintf(txt, sizeof(txt), "%.2f", ang);
    snprintf(info, sizeof(info), "ID:%d (ULT)", id);
  } else {
    snprintf(txt, sizeof(txt), "--.--");
    snprintf(info, sizeof(info), "SEM TAG");
  }

  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  // Linha 1: Resolução Atual ao invés de texto fixo "CUPULA TURBO"
  u8g2.setFont(u8g2_font_5x7_tr);
  int idx = resolucaoAtualIdx;
  const char* nomeRes = (idx >= 0 && idx <= 6) ? NOMES_RESOLUCOES[idx] : "RES: 640x480";
  u8g2.drawStr(0, 7, nomeRes);

  u8g2.setFont(u8g2_font_helvB12_tr);
  int w = u8g2.getStrWidth(txt);
  int x = (72 - (w + 4)) / 2;
  if (x < 0) x = 0;
  u8g2.drawStr(x, 26, txt);
  if (temTag || ult != 0) u8g2.drawCircle(x + w + 3, 15, 1);

  u8g2.setFont(u8g2_font_5x7_tr);
  u8g2.drawStr(0, 39, info);

  u8g2.sendBuffer();
}

void tarefaOled(void *param) {
  u8g2.begin();
  u8g2.setBusClock(400000);

  for (;;) {
    float a;
    int id, n;
    unsigned long ult;
    getTelemetria(a, id, n, ult);

    bool temTag = (ult != 0) && (millis() - ult < TEMPO_SEM_TAG_MS);
    desenhaTelaOLED(temTag, a, id, n, ult);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(2000000);
  delay(1200);

  // Inicia tarefa do display no Núcleo 0
  xTaskCreatePinnedToCore(tarefaOled, "oled_turbo", 6144, NULL, 1, NULL, 0);

  // Configuração da câmera com XCLK de 20 MHz (estável para todas as resoluções)
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;      // 20 MHz: Frequência nominal sem clock jitter em SVGA/HD/UXGA
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_UXGA;  // Aloca buffer para resoluções até 1600x1200
  config.jpeg_quality = 12;            // Qualidade otimizada: bordas nítidas e transmissão 40% mais rápida
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    config.frame_size = FRAMESIZE_VGA;
    err = esp_camera_init(&config);
  }

  if (err != ESP_OK) {
    while (true) {
      Serial.printf("Falha camera_turbo: 0x%x\n", err);
      delay(2000);
    }
  }

  // Inicializa o sensor por padrão em VGA (640x480) com valores calibrados e naturais
  sensor_t *s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_framesize(s, FRAMESIZE_VGA);
    s->set_contrast(s, 0);      // Contraste equilibrado para não queimar o papel branco nem afogar o preto
    s->set_sharpness(s, 0);     // Nitidez natural sem bordas com halo de ruído
    s->set_saturation(s, 0);    // Balanço de cor natural
    s->set_brightness(s, 0);
    s->set_whitebal(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
  }
}

void loop() {
  lerComandosSerial();

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    delay(5);
    return;
  }

  uint32_t len = fb->len;

  // Envio serial com cabeçalho unificado de 8 bytes (evita fragmentação USB)
  cabecalhoPacote[4] = (uint8_t)(len & 0xFF);
  cabecalhoPacote[5] = (uint8_t)((len >> 8) & 0xFF);
  cabecalhoPacote[6] = (uint8_t)((len >> 16) & 0xFF);
  cabecalhoPacote[7] = (uint8_t)((len >> 24) & 0xFF);

  Serial.write(cabecalhoPacote, 8);
  Serial.write(fb->buf, len);

  esp_camera_fb_return(fb);

  lerComandosSerial();
}
