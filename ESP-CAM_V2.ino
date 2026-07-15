/*
 * ============================================================
 *  ESP-CAM V2 — Firmware da Câmera (AI-THINKER)
 *  Projeto: Seguidor de Linha com Visão Computacional
 *  Instituição: IFES / Grupo GAIN
 * ============================================================
 *
 *  MUDANÇA EM RELAÇÃO AO ORIGINAL:
 *  - Mensagem UDP alterada de "ESP_PRONTO" para "CAM_PRONTO"
 *    para que o Python diferencie câmera e motor na rede.
 *
 *  Resto do código é 100% idêntico ao ESP-CAM.ino original.
 * ============================================================
 */

#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>

// ==========================================
// 1. CONFIGURAÇÕES DE REDE
// ==========================================
const char* ssid = "JULES-NOTEBOOK 5396";
const char* password = ";42x0Y80";

// ==========================================
// 2. CONFIGURAÇÕES DO UDP (Para avisar o Python)
// ==========================================
WiFiUDP udp;
const char* notebookIP = "192.168.137.1"; // O IP que o seu notebook assume no Hotspot
const int udpPort = 5005;

// ==========================================
// 3. PINAGEM EXATA DO SEU MODELO (AI-THINKER)
// ==========================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WiFiServer server(80);

void setup() {
  Serial.begin(115200);
  Serial.println();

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
  
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA; // Resolução padrão 640x480
  config.jpeg_quality = 12;          
  config.fb_count = 1;

  // Inicializa a câmera
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Falha na câmera! Erro: 0x%x", err);
    return;
  }

  // Conecta ao Wi-Fi
  Serial.print("Conectando em: ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  
  Serial.println("\nWi-Fi Conectado!");

  // --- MUDANÇA V2: Mensagem diferenciada ---
  udp.beginPacket(notebookIP, udpPort);
  udp.print("CAM_PRONTO");   // Era: "ESP_PRONTO"
  udp.endPacket();
  Serial.println("Sinal UDP 'CAM_PRONTO' enviado para o notebook!");
  // ------------------------------------------

  server.begin();
  
  Serial.println("==============================================");
  Serial.print("Servidor iniciado em: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/stream");
  Serial.println("==============================================");
}

void loop() {
  WiFiClient client = server.available();
  if (client) {
    String request = client.readStringUntil('\r');
    client.flush();

    if (request.indexOf("GET /stream") != -1) {
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: multipart/x-mixed-replace; boundary=frame");
      client.println();

      while (client.connected()) {
        camera_fb_t * fb = esp_camera_fb_get();
        if (!fb) {
          Serial.println("Erro no frame");
          break;
        }

        client.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
        client.write(fb->buf, fb->len);
        client.println("\r\n");

        esp_camera_fb_return(fb);
      }
    }
    client.stop();
  }
}
