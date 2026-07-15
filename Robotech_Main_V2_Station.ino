/*
 * ============================================================
 *  Robocar Robotech V2 — Firmware Principal (STATION MODE)
 *  Projeto: Seguidor de Linha com Visão Computacional
 *  Instituição: IFES / Grupo GAIN
 * ============================================================
 *
 *  MUDANÇAS EM RELAÇÃO AO ORIGINAL (Robotech_Main_V2.ino):
 *  -------------------------------------------------------
 *  1. Wi-Fi trocado de AP (rede própria "TOPICOS") para
 *     STATION (conecta na rede do notebook, mesma da ESP-CAM).
 *  2. Adicionado anúncio UDP "MOTOR_PRONTO" para que o Python
 *     descubra o IP do motor automaticamente.
 *  3. O loop() de controle dos motores via HTTP é IDÊNTICO.
 *     O motor_pid.h NÃO foi alterado.
 *
 *  PROTOCOLO DE COMANDO (inalterado)
 *  ----------------------------------
 *  GET /motor?m=<motor>&s=<velocidade>
 *
 *    <motor>      : 'A' ou 'E'  → Motor Esquerdo
 *                   'B' ou 'D'  → Motor Direito
 *    <velocidade> : Inteiro de -100 a 100
 * ============================================================
 */

#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiUdp.h>          // Adicionado para descoberta UDP
#include "motor_pid.h"

// ── Rede Wi-Fi do notebook (mesma da ESP-CAM) ───────────────
const char *ssid     = "JULES-NOTEBOOK 5396";
const char *password = ";42x0Y80";

// ── UDP para avisar o Python que o motor está online ─────────
WiFiUDP udp;
const char* notebookIP = "192.168.137.1";  // IP do hotspot do notebook
const int udpPort = 5005;

// ── Servidor TCP na porta 80 (HTTP) ──────────────────────────
WiFiServer server(80);

// ─────────────────────────────────────────────────────────────
//  SETUP: executado uma vez ao ligar o ESP32
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // Inicializa o sistema PID dos motores (definido em motor_pid.h)
  inicializarMotores();

  // ── STATION MODE (conecta na rede do notebook) ─────────────
  Serial.print("Conectando em: ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi Conectado!");
  Serial.print("IP atribuido: ");
  Serial.println(WiFi.localIP());

  // ── Anuncia para o Python via UDP ──────────────────────────
  udp.beginPacket(notebookIP, udpPort);
  udp.print("MOTOR_PRONTO");
  udp.endPacket();
  Serial.println("Sinal UDP 'MOTOR_PRONTO' enviado para o notebook!");

  server.begin();
  Serial.println("Servidor HTTP iniciado. Aguardando comandos de motor...");
}

// ─────────────────────────────────────────────────────────────
//  LOOP: executado continuamente (INALTERADO do original)
// ─────────────────────────────────────────────────────────────
void loop() {
  WiFiClient client = server.available();

  if (client) {
    Serial.println("Novo cliente conectado.");
    String currentLine = "";

    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        Serial.write(c);

        if (c == '\n') {
          // Linha em branco = fim dos headers HTTP → envia resposta
          if (currentLine.length() == 0) {
            client.println("HTTP/1.1 200 OK");
            client.println("Content-type:text/html");
            client.println();
            client.print("<html><body>");
            client.print("<h1>ESP32 Motor Controller (Station Mode)</h1>");
            client.print("<p>Use /motor?m=A|B&s=(-100 a 100) para controlar os motores</p>");
            client.print("</body></html>");
            break;
          } else {
            currentLine = "";
          }
        } else if (c != '\r') {
          currentLine += c;
        }

        // ── Processa comando de motor ─────────────────────────
        if (currentLine.startsWith("GET /motor")) {
          int motorIndex = currentLine.indexOf("m=");
          int speedIndex = currentLine.indexOf("s=");
          int endIndex   = currentLine.indexOf(" HTTP/");

          if (motorIndex != -1 && speedIndex != -1 && endIndex != -1) {
            char   motorChar = currentLine.charAt(motorIndex + 2);
            String speedStr  = currentLine.substring(speedIndex + 2, endIndex);
            int    speed     = constrain(speedStr.toInt(), -100, 100);

            // Mapeamento de identificadores:
            //   'A' ou 'E'  → Motor Esquerdo (objeto motorA)
            //   'B' ou 'D'  → Motor Direito  (objeto motorB)
            String motorLabel;
            if      (motorChar == 'A' || motorChar == 'E') motorLabel = "E";
            else if (motorChar == 'B' || motorChar == 'D') motorLabel = "D";
            else {
              Serial.print("Motor desconhecido: "); Serial.println(motorChar);
              continue;
            }

            Serial.print("Motor "); Serial.print(motorLabel);
            Serial.print(" | velocidade: "); Serial.println(speed);

            // Envia o setpoint (em % de RPM máximo) ao controlador PID
            setVelocidade(motorLabel, speed);
          }
        }
      }
    }

    client.stop();
    Serial.println("Cliente desconectado.");
  }
}
