// ============================================================
//  COMPUTADOR DE BORDO PARA TELEMETRIA AGRICOLA - SIMULACAO NO WOKWI
//  O sistema completo em UM ESP32 so, com FreeRTOS:
//    monitoramento (temperatura, LEDs, buzzer, botao)
//    telemetria    (GPS, RPM)
//    painel        (tela touch com as telas GPS / MOTOR / PERC / TUDO)
//
//  No hardware real sao tres placas (ESP32 de monitoramento, ESP32 central
//  e Arduino Uno com a tela). Aqui tudo roda numa placa so, e as ligacoes
//  seriais entre elas viram filas, caixa de correio e mutex do FreeRTOS.
//  A temperatura tem tres estados, como no sistema real:
//    ESTAVEL (ate 35 C), ATENCAO (36 a 60 C) e CRITICO (acima de 60 C).
//  No estado CRITICO, se a tela estiver em espera, a tela MOTOR abre sozinha.
//
//  O que o Wokwi NAO tem, e o que foi usado no lugar:
//    BMP280                -> sensor NTC (mude a temperatura clicando nele)
//    GPS NEO-6M            -> frases NMEA geradas pelo proprio programa:
//                             um trator andando em faixas de 60 m
//    Sensor infravermelho  -> botao "Sensor IR": cada toque = 1 volta
//    Uno + tela MCUFRIEND  -> tela ILI9341 com touch capacitivo (FT6206)
//
//  COMO USAR
//    Botao azul (GPIO19): troca modo REAL <-> SIMULACAO
//      REAL      : temperatura do sensor NTC, LEDs e buzzer apagados
//      SIMULACAO : 20 -> 120 C, 10 s em cada faixa (verde/amarelo/vermelho)
//    Toque na tela: GPS, MOTOR, PERC (mapa) ou TUDO; na tela PERC, ZERAR
//      zera o percurso; tocar no titulo volta para a espera.
//    Botao "Sensor IR" (GPIO14): toque varias vezes para ver o RPM.
//    Serial: m p n r s h (iguais ao codigo real)
//
//  TAREFAS (prioridade: maior numero = mais urgente)
//    Monitoramento: LEDs(5) Controle(4) Comandos(3) Buzzer(3)
//                   Temperatura(2) Log(1)
//    Telemetria   : GPS(2) IR(2)
//    Painel       : Toque(3) Tela(1)
// ============================================================
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_FT6206.h>
#include <TinyGPSPlus.h>

// ------------------------------------------------------------
//  PINOS
// ------------------------------------------------------------
// Monitoramento (iguais aos da unidade de monitoramento real)
#define PINO_LED_VERDE     25
#define PINO_LED_AMARELO   26
#define PINO_LED_VERMELHO  27
#define PINO_BOTAO         19
#define PINO_BUZZER        18
#define PINO_NTC           34     // no real: BMP280 no I2C
// Telemetria (no real fica no GPIO27 do ESP32 central; aqui o 27 e do LED vermelho)
#define PINO_IR            14
// Tela (no real: Arduino Uno)
#define TFT_SCK            33
#define TFT_MOSI           32
#define TFT_MISO           35
#define TFT_CS              5
#define TFT_DC              2
#define TFT_RST             4
#define TOQUE_SDA          21
#define TOQUE_SCL          22

// ------------------------------------------------------------
//  CONFIGURACAO (igual ao codigo real)
// ------------------------------------------------------------
#define LIMITE_VERDE      35.0f
#define LIMITE_AMARELO    60.0f

#define BUZZER_FREQ_HZ    2500
#define BUZZER_BIP_MS     60
#define BUZZER_PAUSA_MAX  1000
#define BUZZER_PAUSA_MIN  100
#define BUZZER_PAUSA_VERM 40

#define PERIODO_LEITURA_MS 1000
#define LEITURAS_POR_FAIXA 10
#define DEBOUNCE_MS        250
#define PERIODO_TELA_MS    1500   // no real: o ESP32 manda um pacote a cada 1,5 s
#define PULSOS_POR_VOLTA   1
#define NTC_BETA           3950

struct Faixa { float inicio; float fim; };
static const Faixa FAIXAS[] = {
  {  20.0f,  35.0f },   // verde
  {  36.0f,  60.0f },   // amarelo
  {  61.0f, 120.0f },   // vermelho
};
#define NUM_FAIXAS (sizeof(FAIXAS) / sizeof(FAIXAS[0]))

#define PRIO_LOG          1
#define PRIO_TELA         1
#define PRIO_TEMPERATURA  2
#define PRIO_GPS          2
#define PRIO_IR           2
#define PRIO_COMANDOS     3
#define PRIO_BUZZER       3
#define PRIO_TOQUE        3
#define PRIO_CONTROLE     4
#define PRIO_LEDS         5

// ------------------------------------------------------------
//  TIPOS DE DADOS
// ------------------------------------------------------------
enum Comando : uint8_t { CMD_MODO, CMD_PAUSAR, CMD_PROXIMA, CMD_REINICIAR };

struct Leitura {
  float temperatura;
  bool  simulacao;
  bool  pausado;
};

enum TipoLog : uint8_t { LOG_LEITURA, LOG_MENSAGEM };
struct RegistroLog {
  TipoLog     tipo;
  uint32_t    tempoMs;
  Leitura     leitura;
  uint32_t    nivel;
  bool        mudou;
  const char *texto;
};

// Pedidos da tela (no real: PEDIR:n, ZERAR e PARAR pela serial)
enum PedidoTela : int8_t { PEDIR_ESPERA = -1, PEDIR_GPS = 0, PEDIR_MOTOR = 1,
                           PEDIR_PERCURSO = 2, PEDIR_TUDO = 3, PEDIR_ZERAR = 10 };

// Dados da telemetria (no real: o pacote "lat,lon,sat,vel,rpm,temp,percurso,x,y")
struct DadosTelemetria {
  double lat, lon;
  bool   gpsValido;
  int    satelites;
  float  velocidade;
  int    rpm;
  double distancia;
  int    posX, posY;
};

// ------------------------------------------------------------
//  OBJETOS DO FreeRTOS
// ------------------------------------------------------------
QueueHandle_t      filaBotoes;
QueueHandle_t      filaComandos;
QueueHandle_t      filaTemperatura;
QueueHandle_t      filaLog;
QueueHandle_t      caixaTemperatura;   // Controle -> Buzzer e Tela
QueueHandle_t      filaTela;           // Toque -> Tela
EventGroupHandle_t grupoNivel;
SemaphoreHandle_t  mutexDados;         // protege 'dados' (GPS e IR escrevem, Tela le)
TaskHandle_t       hTarefaGPS;

#define BIT_VERDE     (1 << 0)
#define BIT_AMARELO   (1 << 1)
#define BIT_VERMELHO  (1 << 2)
#define BIT_REAL      (1 << 3)
#define BIT_MUDOU     (1 << 4)
#define BIT_CONFIRMA  (1 << 5)
#define BIT_MUDO      (1 << 6)
#define BITS_NIVEL    (BIT_VERDE | BIT_AMARELO | BIT_VERMELHO | BIT_REAL)

DadosTelemetria dados = {};
TinyGPSPlus     gps;
Adafruit_ILI9341 tft(&SPI, TFT_DC, TFT_CS, TFT_RST);
Adafruit_FT6206  toque;

volatile unsigned long contadorIR = 0;
volatile unsigned long ultimoPulsoIR = 0;

// ============================================================
//  FUNCOES DE APOIO
// ============================================================
static void logMensagem(const char *texto) {
  RegistroLog reg = {};
  reg.tipo    = LOG_MENSAGEM;
  reg.tempoMs = millis();
  reg.texto   = texto;
  xQueueSend(filaLog, &reg, 0);
}

static const char *nomeNivel(uint32_t nivel) {
  if (nivel & BIT_REAL)     return "apagados (modo real)";
  if (nivel & BIT_VERMELHO) return "VERMELHO";
  if (nivel & BIT_AMARELO)  return "AMARELO";
  return "verde";
}

static void buzzer(bool ligado) {
  if (ligado) tone(PINO_BUZZER, BUZZER_FREQ_HZ);
  else        noTone(PINO_BUZZER);
}

// Sensor NTC do Wokwi (no lugar do BMP280)
static float lerSensorReal() {
  int a = analogRead(PINO_NTC);
  if (a <= 0 || a >= 4095) return NAN;
  return 1.0f / (log(1.0f / (4095.0f / a - 1.0f)) / NTC_BETA + 1.0f / 298.15f) - 273.15f;
}

// ============================================================
//  INTERRUPCOES
// ============================================================
static volatile TickType_t ultimoToque = 0;

void IRAM_ATTR isrBotao() {
  TickType_t agora = xTaskGetTickCountFromISR();
  if (agora - ultimoToque < pdMS_TO_TICKS(DEBOUNCE_MS)) return;
  ultimoToque = agora;
  uint8_t botao = 1;
  BaseType_t acordou = pdFALSE;
  xQueueSendFromISR(filaBotoes, &botao, &acordou);
  if (acordou) portYIELD_FROM_ISR();
}

void IRAM_ATTR isrIR() {
  unsigned long agora = millis();
  if (agora - ultimoPulsoIR > 15) {
    contadorIR++;
    ultimoPulsoIR = agora;
  }
}

// ============================================================
//  MONITORAMENTO - mesmas tarefas do ESP32 de monitoramento
// ============================================================
void tarefaComandos(void *) {
  for (;;) {
    Comando cmd;
    bool temComando = false;
    uint8_t botao;

    if (xQueueReceive(filaBotoes, &botao, pdMS_TO_TICKS(50)) == pdTRUE) {
      temComando = true;
      cmd = CMD_MODO;
      xEventGroupSetBits(grupoNivel, BIT_CONFIRMA);
      logMensagem("Botao: trocar modo");
    } else if (Serial.available()) {
      char c = tolower(Serial.read());
      temComando = true;
      switch (c) {
        case 'm': cmd = CMD_MODO;      logMensagem("Tecla m: trocar modo");      break;
        case 'p': cmd = CMD_PAUSAR;    logMensagem("Tecla p: pausar/continuar"); break;
        case 'n': cmd = CMD_PROXIMA;   logMensagem("Tecla n: proxima cor");      break;
        case 'r': cmd = CMD_REINICIAR; logMensagem("Tecla r: reiniciar");        break;
        case 's':
          if (xEventGroupGetBits(grupoNivel) & BIT_MUDO) {
            xEventGroupClearBits(grupoNivel, BIT_MUDO);
            logMensagem("Tecla s: buzzer LIGADO");
          } else {
            xEventGroupSetBits(grupoNivel, BIT_MUDO);
            logMensagem("Tecla s: buzzer SILENCIADO");
          }
          temComando = false;
          break;
        case 'h':
          logMensagem("Comandos: botao/m=modo  p=pausar  n=proxima cor  r=reiniciar  s=silenciar");
          temComando = false;
          break;
        default:
          temComando = false;
      }
    }
    if (temComando) xQueueSend(filaComandos, &cmd, 0);
  }
}

void tarefaTemperatura(void *) {
  size_t faixa = 0;
  int    passo = 0;
  bool   pausado = false;
  bool   simulacao = false;   // comeca no modo REAL

  logMensagem(">> Modo REAL: temperatura do sensor, LEDs apagados");

  for (;;) {
    Leitura l;
    l.simulacao = simulacao;
    l.pausado   = simulacao && pausado;
    if (!simulacao) {
      l.temperatura = lerSensorReal();
    } else {
      const Faixa &f = FAIXAS[faixa];
      l.temperatura = f.inicio + (f.fim - f.inicio) * passo / (LEITURAS_POR_FAIXA - 1);
      if (!pausado && ++passo >= LEITURAS_POR_FAIXA) {
        passo = 0;
        faixa = (faixa + 1) % NUM_FAIXAS;
      }
    }
    xQueueSend(filaTemperatura, &l, 0);

    Comando cmd;
    if (xQueueReceive(filaComandos, &cmd, pdMS_TO_TICKS(PERIODO_LEITURA_MS)) == pdTRUE) {
      switch (cmd) {
        case CMD_MODO:
          simulacao = !simulacao;
          if (simulacao) {
            faixa = 0; passo = 0; pausado = false;
            logMensagem(">> Modo SIMULACAO: teste de 20 a 120 C com LEDs e buzzer");
          } else {
            logMensagem(">> Modo REAL: temperatura do sensor, LEDs apagados");
          }
          break;
        case CMD_PAUSAR:
          if (!simulacao) { logMensagem(">> Pausar so vale na simulacao"); break; }
          pausado = !pausado;
          logMensagem(pausado ? ">> Simulacao PAUSADA" : ">> Simulacao CONTINUANDO");
          break;
        case CMD_PROXIMA:
          if (!simulacao) { logMensagem(">> Proxima cor so vale na simulacao"); break; }
          faixa = (faixa + 1) % NUM_FAIXAS;
          passo = 0;
          logMensagem(">> Pulando para a proxima cor");
          break;
        case CMD_REINICIAR:
          faixa = 0; passo = 0; pausado = false;
          logMensagem(">> Simulacao reiniciada do verde (20 C)");
          break;
      }
    }
  }
}

void tarefaControle(void *) {
  uint32_t nivelAtual = 0;
  Leitura l;
  for (;;) {
    xQueueReceive(filaTemperatura, &l, portMAX_DELAY);

    float t = l.temperatura;
    uint32_t novoNivel;
    if (!l.simulacao)            novoNivel = BIT_REAL;
    else if (t > LIMITE_AMARELO) novoNivel = BIT_VERMELHO;
    else if (t > LIMITE_VERDE)   novoNivel = BIT_AMARELO;
    else                         novoNivel = BIT_VERDE;

    bool mudou = (novoNivel != nivelAtual);
    if (mudou) {
      nivelAtual = novoNivel;
      xEventGroupClearBits(grupoNivel, BITS_NIVEL);
      xEventGroupSetBits(grupoNivel, novoNivel | BIT_MUDOU);
    }

    // Caixa de correio: Buzzer e Tela leem a temperatura mais nova
    // (no real: a tarefa Envio manda esse valor ao ESP32 de telemetria)
    xQueueOverwrite(caixaTemperatura, &t);

    RegistroLog reg = {};
    reg.tipo    = LOG_LEITURA;
    reg.tempoMs = millis();
    reg.leitura = l;
    reg.nivel   = novoNivel;
    reg.mudou   = mudou;
    xQueueSend(filaLog, &reg, 0);
  }
}

void tarefaLeds(void *) {
  for (;;) {
    EventBits_t recebidos = xEventGroupWaitBits(grupoNivel, BIT_MUDOU | BIT_CONFIRMA,
                                                pdTRUE, pdFALSE, portMAX_DELAY);
    if (recebidos & BIT_CONFIRMA) {
      digitalWrite(PINO_LED_VERDE, HIGH);
      digitalWrite(PINO_LED_AMARELO, HIGH);
      digitalWrite(PINO_LED_VERMELHO, HIGH);
      vTaskDelay(pdMS_TO_TICKS(150));
    }
    EventBits_t nivel = xEventGroupGetBits(grupoNivel);
    digitalWrite(PINO_LED_VERDE,    (nivel & BIT_VERDE)    ? HIGH : LOW);
    digitalWrite(PINO_LED_AMARELO,  (nivel & BIT_AMARELO)  ? HIGH : LOW);
    digitalWrite(PINO_LED_VERMELHO, (nivel & BIT_VERMELHO) ? HIGH : LOW);
  }
}

void tarefaBuzzer(void *) {
  float t = 0;
  for (;;) {
    xQueuePeek(caixaTemperatura, &t, 0);
    EventBits_t estado = xEventGroupGetBits(grupoNivel);
    bool silencio = (estado & BIT_REAL) || (estado & BIT_MUDO) || isnan(t) || t <= LIMITE_VERDE;
    if (silencio) {
      buzzer(false);
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    uint32_t pausa;
    if (t > LIMITE_AMARELO) {
      pausa = BUZZER_PAUSA_VERM;
    } else {
      float f = (t - LIMITE_VERDE) / (LIMITE_AMARELO - LIMITE_VERDE);
      pausa = BUZZER_PAUSA_MAX - f * (BUZZER_PAUSA_MAX - BUZZER_PAUSA_MIN);
    }
    buzzer(true);
    vTaskDelay(pdMS_TO_TICKS(BUZZER_BIP_MS));
    buzzer(false);
    vTaskDelay(pdMS_TO_TICKS(pausa));
  }
}

void tarefaLog(void *) {
  RegistroLog reg;
  for (;;) {
    xQueueReceive(filaLog, &reg, portMAX_DELAY);
    if (reg.tipo == LOG_MENSAGEM) {
      Serial.printf("[%6lu ms] %s\n", (unsigned long)reg.tempoMs, reg.texto);
      continue;
    }
    if (reg.mudou)
      Serial.printf("\n>>> LEDs: %s\n", nomeNivel(reg.nivel));
    const char *modo = reg.leitura.simulacao ? "SIM " : "REAL";
    if (isnan(reg.leitura.temperatura))
      Serial.printf("[%6lu ms] [%s] SEM LEITURA DO SENSOR\n", (unsigned long)reg.tempoMs, modo);
    else
      Serial.printf("[%6lu ms] [%s] Temperatura: %5.1f C -> LEDs %s%s\n",
                    (unsigned long)reg.tempoMs, modo, reg.leitura.temperatura,
                    nomeNivel(reg.nivel), reg.leitura.pausado ? "  (PAUSADO)" : "");
  }
}

// ============================================================
//  TELEMETRIA - GPS e RPM (mesma logica do ESP32 de telemetria)
// ============================================================

// --- GPS simulado: monta frases NMEA como as do NEO-6M ---
static const double LAT_INICIO = -15.601200;   // um ponto qualquer de lavoura
static const double LON_INICIO = -56.098800;
static const float  VEL_TRATOR_KMH = 18.0f;
static const float  FAIXA_COMPRIMENTO_M = 60.0f;
static const float  FAIXA_LARGURA_M     = 12.0f;

static void coordenadaNMEA(char *saida, double graus, bool latitude) {
  double a = fabs(graus);
  int g = (int)a;
  double minutos = (a - g) * 60.0;
  if (latitude) sprintf(saida, "%02d%07.4f,%c", g, minutos, graus < 0 ? 'S' : 'N');
  else          sprintf(saida, "%03d%07.4f,%c", g, minutos, graus < 0 ? 'W' : 'E');
}

static void entregarAoGPS(const char *corpo) {   // calcula o checksum e "recebe" a frase
  uint8_t cs = 0;
  for (const char *p = corpo; *p; p++) cs ^= (uint8_t)*p;
  char frase[120];
  snprintf(frase, sizeof(frase), "$%s*%02X\r\n", corpo, cs);
  for (const char *p = frase; *p; p++) gps.encode(*p);
}

// Trator andando em faixas, como numa lavoura: sobe 60 m, anda 12 m, desce 60 m...
static void gerarNMEA(uint32_t segundo) {
  static float x = 0, y = 0, rumo = 0;   // metros a partir do inicio; rumo em graus
  static int   sentido = 1;              // 1 = subindo, -1 = descendo
  static bool  virando = false;
  static float andadoNaVirada = 0;

  float passo = VEL_TRATOR_KMH / 3.6f;   // metros por segundo
  if (!virando) {
    y += sentido * passo;
    rumo = (sentido > 0) ? 0 : 180;
    if (y >= FAIXA_COMPRIMENTO_M || y <= 0) {
      y = constrain(y, 0.0f, FAIXA_COMPRIMENTO_M);
      virando = true; andadoNaVirada = 0;
    }
  } else {
    x += passo; andadoNaVirada += passo; rumo = 90;
    if (andadoNaVirada >= FAIXA_LARGURA_M) { virando = false; sentido = -sentido; }
  }

  double lat = LAT_INICIO + y / 111320.0;
  double lon = LON_INICIO + x / (111320.0 * cos(radians(LAT_INICIO)));
  char la[20], lo[20], corpo[100];
  coordenadaNMEA(la, lat, true);
  coordenadaNMEA(lo, lon, false);
  uint32_t h = (12 + segundo / 3600) % 24, m = (segundo / 60) % 60, s = segundo % 60;

  snprintf(corpo, sizeof(corpo), "GPGGA,%02lu%02lu%02lu.00,%s,%s,1,08,0.9,180.0,M,0.0,M,,",
           (unsigned long)h, (unsigned long)m, (unsigned long)s, la, lo);
  entregarAoGPS(corpo);
  snprintf(corpo, sizeof(corpo), "GPRMC,%02lu%02lu%02lu.00,A,%s,%s,%.1f,%.1f,291126,,,A",
           (unsigned long)h, (unsigned long)m, (unsigned long)s, la, lo,
           VEL_TRATOR_KMH / 1.852f, rumo);
  entregarAoGPS(corpo);
}

void tarefaGPS(void *) {
  double latInicio = 0, lonInicio = 0, ultimaLat = 0, ultimaLon = 0;
  uint32_t segundo = 0;
  TickType_t ultimoDespertar = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&ultimoDespertar, pdMS_TO_TICKS(1000));   // o NEO-6M manda 1 vez por segundo
    gerarNMEA(segundo++);

    // Pedido de ZERAR vindo da tela (notificacao direta para esta tarefa)
    bool zerar = ulTaskNotifyTake(pdTRUE, 0) > 0;

    xSemaphoreTake(mutexDados, portMAX_DELAY);
    if (gps.satellites.isValid()) dados.satelites = gps.satellites.value();
    if (gps.location.isValid()) {
      dados.gpsValido  = true;
      dados.lat        = gps.location.lat();
      dados.lon        = gps.location.lng();
      dados.velocidade = gps.speed.kmph();

      if (latInicio == 0.0 || zerar) {
        latInicio = ultimaLat = dados.lat;
        lonInicio = ultimaLon = dados.lon;
        dados.distancia = 0;
      } else {
        double trecho = TinyGPSPlus::distanceBetween(ultimaLat, ultimaLon, dados.lat, dados.lon);
        if (trecho >= 2.0 && dados.velocidade > 1.0) {
          dados.distancia += trecho;
          ultimaLat = dados.lat;
          ultimaLon = dados.lon;
        }
      }
      dados.posY = (int)((dados.lat - latInicio) * 111320.0);
      dados.posX = (int)((dados.lon - lonInicio) * 111320.0 * cos(radians(latInicio)));
    }
    xSemaphoreGive(mutexDados);
  }
}

void tarefaIR(void *) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    noInterrupts();
    unsigned long voltas = contadorIR;
    contadorIR = 0;
    interrupts();

    xSemaphoreTake(mutexDados, portMAX_DELAY);
    dados.rpm = (voltas * 60) / PULSOS_POR_VOLTA;
    xSemaphoreGive(mutexDados);
  }
}

// ============================================================
//  PAINEL - mesmas telas do Arduino Uno
// ============================================================
#define FUNDO    0x0841
#define CARD     0x18E3
#define BORDA    0x39E7
#define GRADE    0x1926
#define BRANCO   0xFFFF
#define CIANO    0x07FF
#define VERDE    0x07E0
#define AMARELO  0xFFE0
#define VERMELHO 0xF800

static int telaAtual = PEDIR_ESPERA;   // so a tarefa Tela usa (e a unica que desenha)
static int16_t rotaX[45], rotaY[45];
static int totalPontos = 0;

static uint16_t corTemperatura(float t) {
  if (t > LIMITE_AMARELO) return VERMELHO;
  if (t > LIMITE_VERDE)   return AMARELO;
  return VERDE;
}

// Estado enviado pela unidade de monitoramento no sistema real
static const char *nomeEstado(float t) {
  if (t > LIMITE_AMARELO) return "CRITICO";
  if (t > LIMITE_VERDE)   return "ATENCAO";
  return "ESTAVEL";
}

static void desenharMapa() {
  tft.fillRect(10, 37, 170, 143, FUNDO);
  for (int gx = 44; gx < 180; gx += 34) tft.drawFastVLine(gx, 37, 143, GRADE);
  for (int gy = 72; gy < 180; gy += 35) tft.drawFastHLine(10, gy, 170, GRADE);

  if (totalPontos == 0) {
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(35, 102); tft.print("Aguardando movimento");
    return;
  }
  int minX = rotaX[0], maxX = rotaX[0], minY = rotaY[0], maxY = rotaY[0];
  for (int i = 1; i < totalPontos; i++) {
    minX = min(minX, (int)rotaX[i]); maxX = max(maxX, (int)rotaX[i]);
    minY = min(minY, (int)rotaY[i]); maxY = max(maxY, (int)rotaY[i]);
  }
  int spanX = max(maxX - minX, 20), spanY = max(maxY - minY, 20);
  int cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  float esc = min(140.0f / spanX, 115.0f / spanY);
  for (int i = 1; i < totalPontos; i++) {
    tft.drawLine(95 + (rotaX[i - 1] - cx) * esc, 108 - (rotaY[i - 1] - cy) * esc,
                 95 + (rotaX[i] - cx) * esc,     108 - (rotaY[i] - cy) * esc, VERDE);
  }
  tft.fillCircle(95 + (rotaX[0] - cx) * esc, 108 - (rotaY[0] - cy) * esc, 3, AMARELO);
  tft.fillCircle(95 + (rotaX[totalPontos - 1] - cx) * esc,
                 108 - (rotaY[totalPontos - 1] - cy) * esc, 4, VERMELHO);
}

static void desenharBase() {
  tft.fillScreen(FUNDO);
  tft.fillRect(0, 0, 320, 28, CARD);
  tft.drawFastHLine(0, 28, 320, CIANO);
  tft.setTextColor(CIANO); tft.setTextSize(2); tft.setCursor(10, 6);

  if (telaAtual == PEDIR_ESPERA) {
    tft.print("SISTEMA EM ESPERA");
    tft.drawRoundRect(20, 55, 280, 110, 10, BORDA);
    tft.setTextColor(BRANCO); tft.setCursor(45, 85); tft.print("Toque em um botao");
    tft.setCursor(45, 115); tft.print("abaixo para ler");
  } else if (telaAtual == PEDIR_GPS) {
    tft.print("COORDENADAS GPS");
    tft.drawRoundRect(10, 38, 300, 85, 8, BORDA);
    tft.drawRoundRect(10, 130, 145, 52, 8, BORDA);
    tft.drawRoundRect(165, 130, 145, 52, 8, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(20, 45); tft.print("POSICAO GEOGRAFICA");
    tft.setCursor(20, 137); tft.print("VELOCIDADE");
    tft.setCursor(175, 137); tft.print("SATELITES");
  } else if (telaAtual == PEDIR_MOTOR) {
    tft.print("TELEMETRIA MOTOR");
    tft.drawRoundRect(10, 38, 300, 82, 8, BORDA);
    tft.drawRoundRect(10, 128, 300, 54, 8, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(20, 45); tft.print("ROTACAO DO MOTOR (RPM)");
    tft.setCursor(20, 135); tft.print("TEMPERATURA E STATUS");
  } else if (telaAtual == PEDIR_PERCURSO) {
    tft.print("MAPA DO PERCURSO");
    tft.drawRect(8, 35, 174, 147, CIANO);
    tft.drawRoundRect(190, 35, 122, 85, 6, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(198, 42); tft.print("DISTANCIA");
    tft.setCursor(198, 82); tft.print("VELOCIDADE");
    tft.fillRoundRect(190, 128, 122, 54, 6, VERMELHO);
    tft.setTextColor(BRANCO); tft.setTextSize(2); tft.setCursor(220, 147); tft.print("ZERAR");
  } else if (telaAtual == PEDIR_TUDO) {
    tft.print("PAINEL GERAL");
    tft.drawRoundRect(8, 35, 148, 72, 6, BORDA);  tft.drawRoundRect(164, 35, 148, 72, 6, BORDA);
    tft.drawRoundRect(8, 113, 148, 72, 6, BORDA); tft.drawRoundRect(164, 113, 148, 72, 6, BORDA);
    tft.setTextSize(1); tft.setTextColor(CIANO);
    tft.setCursor(15, 41);  tft.print("COORDENADAS"); tft.setCursor(171, 41);  tft.print("MOTOR (RPM)");
    tft.setCursor(15, 119); tft.print("TEMPERATURA"); tft.setCursor(171, 119); tft.print("PERCURSO");
  }

  const char *nomes[4] = { "GPS", "MOTOR", "PERC", "TUDO" };
  for (int i = 0; i < 4; i++) {
    int x = i * 80;
    tft.fillRect(x + 2, 194, 76, 44, (telaAtual == i) ? CIANO : CARD);
    tft.drawRect(x + 2, 194, 76, 44, BORDA);
    tft.setTextColor((telaAtual == i) ? FUNDO : BRANCO); tft.setTextSize(2);
    tft.setCursor(x + (80 - (strlen(nomes[i]) * 12)) / 2, 209); tft.print(nomes[i]);
  }
}

static void atualizarValores(const DadosTelemetria &d, float tempC) {
  String lat  = d.gpsValido ? String(d.lat, 6) : "Buscando...";
  String lon  = d.gpsValido ? String(d.lon, 6) : "Buscando...";
  String vel  = String(d.velocidade, 1);
  String sat  = String(d.satelites);
  String rpm  = String(d.rpm);
  String temp = isnan(tempC) ? String("--") : String(tempC, 1);
  String percurso = (d.distancia < 1000.0) ? String((int)d.distancia) + "m"
                                           : String(d.distancia / 1000.0, 2) + "km";
  uint16_t corT = isnan(tempC) ? BRANCO : corTemperatura(tempC);
  String estado = isnan(tempC) ? String("--") : String(nomeEstado(tempC));

  if (telaAtual == PEDIR_GPS) {
    tft.fillRect(18, 60, 285, 55, FUNDO);
    tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(20, 62); tft.print("LAT: " + lat);
    tft.setCursor(20, 90); tft.print("LON: " + lon);
    tft.fillRect(18, 150, 130, 25, FUNDO); tft.setTextColor(BRANCO);
    tft.setCursor(20, 152); tft.print(vel + " km/h");
    tft.fillRect(173, 150, 130, 25, FUNDO); tft.setTextColor(CIANO);
    tft.setCursor(175, 152); tft.print(sat + " ativos");
  } else if (telaAtual == PEDIR_MOTOR) {
    int r = d.rpm;
    uint16_t corR = (r > 5000) ? VERMELHO : ((r > 3500) ? AMARELO : VERDE);
    tft.fillRect(18, 58, 285, 55, FUNDO);
    tft.setTextSize(3); tft.setTextColor(corR);
    tft.setCursor(20, 58); tft.print(rpm + " RPM");
    tft.drawRect(20, 92, 280, 16, BRANCO);
    tft.fillRect(22, 94, map(constrain(r, 0, 7000), 0, 7000, 0, 276), 12, corR);
    tft.fillRect(18, 148, 285, 28, FUNDO);
    tft.setTextSize(3); tft.setTextColor(corT);
    tft.setCursor(20, 148); tft.print(temp + "C");
    tft.setTextSize(2); tft.setCursor(175, 152); tft.print(estado);
  } else if (telaAtual == PEDIR_PERCURSO) {
    desenharMapa();
    tft.fillRect(195, 54, 112, 24, FUNDO); tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(198, 56); tft.print(percurso);
    tft.fillRect(195, 94, 112, 22, FUNDO); tft.setTextColor(CIANO);
    tft.setCursor(198, 96); tft.print(vel + "km/h");
  } else if (telaAtual == PEDIR_TUDO) {
    tft.setTextSize(1); tft.fillRect(14, 55, 136, 45, FUNDO); tft.setTextColor(VERDE);
    tft.setCursor(15, 58); tft.print("LAT: " + lat);
    tft.setCursor(15, 73); tft.print("LON: " + lon);
    tft.setTextColor(AMARELO); tft.setCursor(15, 88); tft.print("VEL: " + vel + " km/h");
    tft.fillRect(170, 55, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(CIANO);
    tft.setCursor(171, 65); tft.print(rpm);
    tft.setTextSize(1); tft.setCursor(171, 88); tft.print("RPM");
    tft.fillRect(14, 133, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(corT);
    tft.setCursor(15, 140); tft.print(temp + " C");
    tft.setTextSize(1); tft.setCursor(15, 165); tft.print(estado);
    tft.fillRect(170, 133, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(171, 145); tft.print(percurso);
    tft.setTextSize(1); tft.setTextColor(BRANCO); tft.setCursor(171, 165); tft.print("SAT: " + sat);
  }
}

// Tarefa TOQUE: le o touch a cada 20 ms e transforma o toque em pedido
void tarefaToque(void *) {
  bool estavaTocando = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    bool tocando = toque.touched();
    if (tocando && !estavaTocando) {          // so a borda: um pedido por toque
      TS_Point p = toque.getPoint();
      // O touch trabalha "em pe" (240 x 320); a tela esta deitada (rotacao 1)
      int x = p.y;
      int y = 239 - p.x;

      int8_t pedido = -2;
      if (y >= 190)                                      pedido = x / 80;   // GPS MOTOR PERC TUDO
      else if (x >= 190 && x <= 312 && y >= 128 && y <= 182) pedido = PEDIR_ZERAR;
      else if (y <= 30)                                  pedido = PEDIR_ESPERA;
      if (pedido != -2) xQueueSend(filaTela, &pedido, 0);
    }
    estavaTocando = tocando;
  }
}

// Tarefa TELA: a unica que desenha. Atualiza a cada 1,5 s ou na hora de um pedido
void tarefaTela(void *) {
  desenharBase();
  for (;;) {
    int8_t pedido;
    if (xQueueReceive(filaTela, &pedido, pdMS_TO_TICKS(PERIODO_TELA_MS)) == pdTRUE) {
      if (pedido == PEDIR_ZERAR) {
        if (telaAtual != PEDIR_PERCURSO) continue;   // ZERAR so existe na tela do mapa
        xTaskNotifyGive(hTarefaGPS);                 // avisa a tarefa GPS
        totalPontos = 0;
        logMensagem("Tela: ZERAR percurso");
      } else {
        telaAtual = pedido;
        static const char *msg[] = { "Tela: GPS", "Tela: MOTOR", "Tela: PERCURSO", "Tela: TUDO" };
        logMensagem(pedido == PEDIR_ESPERA ? "Tela: espera" : msg[pedido]);
      }
      desenharBase();
    }

    // Copia os dados protegidos pelo mutex e libera logo
    DadosTelemetria d;
    xSemaphoreTake(mutexDados, portMAX_DELAY);
    d = dados;
    xSemaphoreGive(mutexDados);
    float tempC = NAN;
    xQueuePeek(caixaTemperatura, &tempC, 0);

    if (d.gpsValido && (totalPontos == 0 ||
        abs(d.posX - rotaX[totalPontos - 1]) >= 2 || abs(d.posY - rotaY[totalPontos - 1]) >= 2)) {
      if (totalPontos >= 45) {
        for (int i = 0; i < 22; i++) { rotaX[i] = rotaX[i * 2]; rotaY[i] = rotaY[i * 2]; }
        totalPontos = 22;
      }
      rotaX[totalPontos] = d.posX; rotaY[totalPontos] = d.posY; totalPontos++;
    }

    // Alerta: no estado CRITICO, com a tela em espera, abre a tela MOTOR sozinha
    if (telaAtual == PEDIR_ESPERA && !isnan(tempC) && tempC > LIMITE_AMARELO) {
      telaAtual = PEDIR_MOTOR;
      logMensagem("Tela: CRITICO -> abrindo a tela MOTOR");
      desenharBase();
    }

    if (telaAtual != PEDIR_ESPERA) atualizarValores(d, tempC);
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n===== Computador de bordo - simulacao do sistema completo =====");

  pinMode(PINO_LED_VERDE, OUTPUT);
  pinMode(PINO_LED_AMARELO, OUTPUT);
  pinMode(PINO_LED_VERMELHO, OUTPUT);
  pinMode(PINO_BUZZER, OUTPUT);
  pinMode(PINO_BOTAO, INPUT_PULLUP);
  pinMode(PINO_IR, INPUT_PULLUP);
  analogReadResolution(12);

  const int leds[] = { PINO_LED_VERDE, PINO_LED_AMARELO, PINO_LED_VERMELHO };
  for (int pino : leds) { digitalWrite(pino, HIGH); delay(200); digitalWrite(pino, LOW); }

  // Tela e touch
  SPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin();
  tft.setRotation(1);
  Wire.begin(TOQUE_SDA, TOQUE_SCL);
  if (!toque.begin(40)) Serial.println("Touch NAO encontrado");

  filaBotoes       = xQueueCreate(5,  sizeof(uint8_t));
  filaComandos     = xQueueCreate(5,  sizeof(Comando));
  filaTemperatura  = xQueueCreate(5,  sizeof(Leitura));
  filaLog          = xQueueCreate(15, sizeof(RegistroLog));
  caixaTemperatura = xQueueCreate(1,  sizeof(float));
  filaTela         = xQueueCreate(5,  sizeof(int8_t));
  grupoNivel       = xEventGroupCreate();
  mutexDados       = xSemaphoreCreateMutex();
  configASSERT(filaBotoes && filaComandos && filaTemperatura && filaLog &&
               caixaTemperatura && filaTela && grupoNivel && mutexDados);

  attachInterrupt(digitalPinToInterrupt(PINO_BOTAO), isrBotao, FALLING);
  attachInterrupt(digitalPinToInterrupt(PINO_IR), isrIR, FALLING);

  Serial.println("Botao azul = REAL <-> SIMULACAO | toque na tela para trocar de tela | h = ajuda");

  // Monitoramento
  xTaskCreate(tarefaLog,         "Log",         3072, nullptr, PRIO_LOG,         nullptr);
  xTaskCreate(tarefaLeds,        "LEDs",        2048, nullptr, PRIO_LEDS,        nullptr);
  xTaskCreate(tarefaControle,    "Controle",    2048, nullptr, PRIO_CONTROLE,    nullptr);
  xTaskCreate(tarefaBuzzer,      "Buzzer",      2048, nullptr, PRIO_BUZZER,      nullptr);
  xTaskCreate(tarefaComandos,    "Comandos",    3072, nullptr, PRIO_COMANDOS,    nullptr);
  xTaskCreate(tarefaTemperatura, "Temperatura", 4096, nullptr, PRIO_TEMPERATURA, nullptr);
  // Telemetria
  xTaskCreate(tarefaGPS,         "GPS",         4096, nullptr, PRIO_GPS,         &hTarefaGPS);
  xTaskCreate(tarefaIR,          "IR",          2048, nullptr, PRIO_IR,          nullptr);
  // Painel
  xTaskCreate(tarefaToque,       "Toque",       3072, nullptr, PRIO_TOQUE,       nullptr);
  xTaskCreate(tarefaTela,        "Tela",        6144, nullptr, PRIO_TELA,        nullptr);
}

void loop() {
  vTaskDelete(nullptr);
}
