// ============================================================
//  UNIDADE DE MONITORAMENTO (SEGURANCA) - computador de bordo com FreeRTOS
//  ESP32 (Wemos D1 R32) + BMP280 + 3 LEDs + 1 botao + buzzer
// ============================================================
//
//  Mede a temperatura do motor, sinaliza o nivel e envia ao ESP32 central
//  a mensagem "temperatura,ESTADO" a cada 1 s, por exemplo "49.3,ATENCAO".
//
//  DOIS MODOS, trocados pelo BOTAO (GPIO19):
//    MODO REAL (ao ligar): temperatura lida do BMP280 e enviada a tela.
//                          Motor desligado: LEDs e buzzer apagados.
//    MODO SIMULACAO      : para testar os alertas. A temperatura sobe de
//                          20 a 120 C, 10 s em cada faixa, e recomeca:
//                            ESTAVEL  20 -> 35 C  LED verde, sem som
//                            ATENCAO  36 -> 60 C  LED amarelo, bipes cada vez mais rapidos
//                            CRITICO  61 -> 120 C LED vermelho, bipes quase continuos
//
//  ESTRUTURA DO SISTEMA (7 tarefas independentes):
//
//  [Botao]--ISR--filaBotoes-->[Comandos]--filaComandos-->[Temperatura]
//  [Serial]------------------>  prio 3                      prio 2
//                                                              |
//                                                      filaTemperatura
//                                                              v
//                       [LEDs] <--EventGroup-- [Controle] --caixaTemperatura--+--> [Buzzer] prio 3
//                       prio 5                   prio 4                       |
//                                                  |                          +--> [Envio]  prio 2
//                              [Log] <--filaLog----+                               (GPIO16 -> GPIO32
//                              prio 1                                               do ESP32 central)
//
//   Temperatura: LE o BMP280 (modo real) ou GERA a simulacao, a cada 1 s,
//                e OBEDECE aos comandos. Depois do setup, e a UNICA que usa o I2C.
//   Controle   : DECIDE o estado (ESTAVEL / ATENCAO / CRITICO) e o nivel dos LEDs.
//   LEDs       : ACIONA os LEDs. Maior prioridade: reage na hora.
//   Log        : UNICA tarefa que ESCREVE no Serial Monitor.
//   Comandos   : TRADUZ o botao e as teclas do Serial em comandos.
//   Buzzer     : APITA mais rapido quanto mais perto do CRITICO (so na simulacao).
//   Envio      : ENVIA "temperatura,ESTADO" ao ESP32 central a cada 1 s.
//   ISR Botao  : interrupcao do botao; so avisa a tarefa Comandos pela fila.
//
//  COMANDOS
//    Botao (GPIO19) ou tecla 'm' : trocar modo REAL <-> SIMULACAO
//    tecla 'p' pausar | 'n' proxima faixa | 'r' reiniciar | 's' silenciar | 'h' ajuda
//
//  Ligacoes (as mesmas da montagem):
//    BMP280  VCC->3V3  GND->GND  SDA->GPIO21  SCL->GPIO22
//    LED verde    GPIO25 -> resistor 220 ohm -> LED -> GND
//    LED amarelo  GPIO26 -> resistor 220 ohm -> LED -> GND
//    LED vermelho GPIO27 -> resistor 220 ohm -> LED -> GND
//    Botao        GPIO19 -> botao -> GND   (pull-up interno)
//    Buzzer ativo GPIO18 -> (+) ; (-) -> GND
//    Envio        GPIO16 -> GPIO32 do ESP32 central  (e GND comum)
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>

// ------------------------------------------------------------
//  CONFIGURACAO
// ------------------------------------------------------------
#define PINO_SDA           21
#define PINO_SCL           22
#define PINO_LED_VERDE     25
#define PINO_LED_AMARELO   26
#define PINO_LED_VERMELHO  27
#define PINO_BOTAO         19     // troca modo real <-> simulacao
#define PINO_BUZZER        18
#define PINO_TX_CENTRAL    16     // envia a temperatura ao GPIO32 do ESP32 central
#define PINO_RX_NAO_USADO  17

#define BAUD_CENTRAL      9600
#define PERIODO_ENVIO_MS  1000

#define LIMITE_ESTAVEL    35.0f   // ate aqui: ESTAVEL (verde)
#define LIMITE_ATENCAO    60.0f   // ate aqui: ATENCAO (amarelo); acima: CRITICO (vermelho)

// Buzzer
#define BUZZER_PASSIVO    0       // 0 = buzzer ATIVO (o da montagem); 1 = PASSIVO
#define BUZZER_FREQ_HZ    2500
#define BUZZER_BIP_MS     60
#define BUZZER_PAUSA_MAX  1000    // pausa no comeco da ATENCAO (bipe lento)
#define BUZZER_PAUSA_MIN  100     // pausa no fim da ATENCAO (bipe rapido)
#define BUZZER_PAUSA_CRIT 40      // pausa no CRITICO (quase continuo)

#define PERIODO_LEITURA_MS 1000
#define LEITURAS_POR_FAIXA 10     // 10 leituras x 1 s = 10 s em cada faixa
#define DEBOUNCE_MS        250

struct Faixa { float inicio; float fim; };
static const Faixa FAIXAS[] = {
  {  20.0f,  35.0f },   // ESTAVEL
  {  36.0f,  60.0f },   // ATENCAO
  {  61.0f, 120.0f },   // CRITICO
};
#define NUM_FAIXAS (sizeof(FAIXAS) / sizeof(FAIXAS[0]))

// Prioridades: quanto MAIOR o numero, mais urgente a tarefa
#define PRIO_LOG          1
#define PRIO_TEMPERATURA  2
#define PRIO_ENVIO        2
#define PRIO_COMANDOS     3
#define PRIO_BUZZER       3
#define PRIO_CONTROLE     4
#define PRIO_LEDS         5

// ------------------------------------------------------------
//  TIPOS DE DADOS TROCADOS ENTRE AS TAREFAS
// ------------------------------------------------------------
enum Comando : uint8_t { CMD_MODO, CMD_PAUSAR, CMD_PROXIMA, CMD_REINICIAR };

enum Estado : uint8_t { ESTAVEL, ATENCAO, CRITICO };
static const char *NOME_ESTADO[] = { "ESTAVEL", "ATENCAO", "CRITICO" };

// Temperatura -> Controle
struct Leitura {
  float temperatura;   // NAN se o sensor falhar
  bool  simulacao;
  bool  pausado;
};

// Controle -> Buzzer e Envio (caixa de correio: so o valor mais novo)
struct Situacao {
  float  temperatura;
  Estado estado;
};

// Qualquer tarefa -> Log
enum TipoLog : uint8_t { LOG_LEITURA, LOG_MENSAGEM };
struct RegistroLog {
  TipoLog     tipo;
  uint32_t    tempoMs;
  Leitura     leitura;
  Estado      estado;
  bool        mudou;
  const char *texto;
};

// ------------------------------------------------------------
//  OBJETOS DO FreeRTOS
// ------------------------------------------------------------
QueueHandle_t      filaBotoes;        // ISR      -> Comandos
QueueHandle_t      filaComandos;      // Comandos -> Temperatura
QueueHandle_t      filaTemperatura;   // Temperatura -> Controle
QueueHandle_t      filaLog;           // todas    -> Log
QueueHandle_t      caixaSituacao;     // Controle -> Buzzer e Envio
EventGroupHandle_t grupoNivel;        // Controle/Comandos -> LEDs e Buzzer

#define BIT_VERDE     (1 << 0)
#define BIT_AMARELO   (1 << 1)
#define BIT_VERMELHO  (1 << 2)
#define BIT_REAL      (1 << 3)   // modo real: motor desligado, LEDs e buzzer apagados
#define BIT_MUDOU     (1 << 4)   // acorda a tarefa dos LEDs
#define BIT_CONFIRMA  (1 << 5)   // botao aceito: pisca os 3 LEDs juntos
#define BIT_MUDO      (1 << 6)   // buzzer silenciado pelo usuario
#define BITS_NIVEL    (BIT_VERDE | BIT_AMARELO | BIT_VERMELHO | BIT_REAL)

Adafruit_BMP280 bmp(&Wire);
bool sensorOk = false;   // escrito no setup e depois so pela tarefa Temperatura

static void logMensagem(const char *texto) {
  RegistroLog reg = {};
  reg.tipo    = LOG_MENSAGEM;
  reg.tempoMs = millis();
  reg.texto   = texto;
  xQueueSend(filaLog, &reg, 0);
}

static Estado calcularEstado(float t) {
  if (t > LIMITE_ATENCAO) return CRITICO;
  if (t > LIMITE_ESTAVEL) return ATENCAO;
  return ESTAVEL;
}

// Procura BMP280 (chip 0x58) ou BME280 (chip 0x60) nos enderecos 0x76 e 0x77
static bool detectarSensor() {
  const uint8_t enderecos[] = { 0x76, 0x77 };
  const uint8_t chips[]     = { 0x58, 0x60 };
  for (uint8_t end : enderecos)
    for (uint8_t chip : chips)
      if (bmp.begin(end, chip)) return true;
  return false;
}

static void buzzer(bool ligado) {
#if BUZZER_PASSIVO
  if (ligado) tone(PINO_BUZZER, BUZZER_FREQ_HZ);
  else        noTone(PINO_BUZZER);
#else
  digitalWrite(PINO_BUZZER, ligado ? HIGH : LOW);
#endif
}

// ============================================================
//  ISR DO BOTAO: curta, so coloca um aviso na fila
// ============================================================
static volatile TickType_t ultimoToque = 0;

void IRAM_ATTR isrBotao() {
  TickType_t agora = xTaskGetTickCountFromISR();
  if (agora - ultimoToque < pdMS_TO_TICKS(DEBOUNCE_MS)) return;   // repique
  ultimoToque = agora;
  uint8_t botao = 1;
  BaseType_t acordou = pdFALSE;
  xQueueSendFromISR(filaBotoes, &botao, &acordou);
  if (acordou) portYIELD_FROM_ISR();
}

// ============================================================
//  TAREFA COMANDOS (prioridade 3)
// ============================================================
void tarefaComandos(void *) {
  for (;;) {
    Comando cmd;
    bool temComando = false;
    uint8_t botao;

    if (xQueueReceive(filaBotoes, &botao, pdMS_TO_TICKS(50)) == pdTRUE) {
      temComando = true;
      cmd = CMD_MODO;
      xEventGroupSetBits(grupoNivel, BIT_CONFIRMA);   // feedback visual do botao
      logMensagem("Botao: trocar modo");
    } else if (Serial.available()) {
      char c = tolower(Serial.read());
      temComando = true;
      switch (c) {
        case 'm': cmd = CMD_MODO;      logMensagem("Tecla m: trocar modo");        break;
        case 'p': cmd = CMD_PAUSAR;    logMensagem("Tecla p: pausar/continuar");   break;
        case 'n': cmd = CMD_PROXIMA;   logMensagem("Tecla n: proxima faixa");      break;
        case 'r': cmd = CMD_REINICIAR; logMensagem("Tecla r: reiniciar");          break;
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
          logMensagem("Comandos: botao/m=modo  p=pausar  n=proxima faixa  r=reiniciar  s=silenciar");
          temComando = false;
          break;
        default:
          temComando = false;
      }
    }
    if (temComando) xQueueSend(filaComandos, &cmd, 0);
  }
}

// ============================================================
//  TAREFA TEMPERATURA (prioridade 2, a cada 1 s ou na hora de um comando)
// ============================================================
void tarefaTemperatura(void *) {
  size_t faixa     = 0;
  int    passo     = 0;
  bool   pausado   = false;
  bool   simulacao = false;   // comeca no modo REAL

  logMensagem(sensorOk ? ">> Modo REAL: temperatura do BMP280, LEDs apagados"
                       : ">> Modo REAL, mas o BMP280 NAO foi encontrado (aperte o botao para simular)");

  for (;;) {
    // 1) Produz a leitura
    Leitura l;
    l.simulacao = simulacao;
    l.pausado   = simulacao && pausado;
    if (!simulacao) {
      if (!sensorOk) sensorOk = detectarSensor();          // tenta de novo (fio solto?)
      l.temperatura = sensorOk ? bmp.readTemperature() : NAN;
    } else {
      const Faixa &f = FAIXAS[faixa];
      l.temperatura = f.inicio + (f.fim - f.inicio) * passo / (LEITURAS_POR_FAIXA - 1);
      if (!pausado && ++passo >= LEITURAS_POR_FAIXA) {
        passo = 0;
        faixa = (faixa + 1) % NUM_FAIXAS;
      }
    }
    xQueueSend(filaTemperatura, &l, 0);

    // 2) Dorme 1 s OU ate chegar um comando
    Comando cmd;
    if (xQueueReceive(filaComandos, &cmd, pdMS_TO_TICKS(PERIODO_LEITURA_MS)) == pdTRUE) {
      switch (cmd) {
        case CMD_MODO:
          simulacao = !simulacao;
          if (simulacao) {
            faixa = 0; passo = 0; pausado = false;
            logMensagem(">> Modo SIMULACAO: teste de 20 a 120 C com LEDs e buzzer");
          } else {
            logMensagem(">> Modo REAL: temperatura do BMP280, LEDs apagados");
          }
          break;
        case CMD_PAUSAR:
          if (!simulacao) { logMensagem(">> Pausar so vale na simulacao"); break; }
          pausado = !pausado;
          logMensagem(pausado ? ">> Simulacao PAUSADA" : ">> Simulacao CONTINUANDO");
          break;
        case CMD_PROXIMA:
          if (!simulacao) { logMensagem(">> Proxima faixa so vale na simulacao"); break; }
          faixa = (faixa + 1) % NUM_FAIXAS;
          passo = 0;
          logMensagem(">> Pulando para a proxima faixa");
          break;
        case CMD_REINICIAR:
          faixa = 0; passo = 0; pausado = false;
          logMensagem(">> Simulacao reiniciada (20 C)");
          break;
      }
    }
  }
}

// ============================================================
//  TAREFA CONTROLE (prioridade 4, acordada pela fila)
//  Decide o estado e o nivel dos LEDs e avisa as outras tarefas.
// ============================================================
void tarefaControle(void *) {
  uint32_t nivelAtual = 0;
  Leitura l;

  for (;;) {
    xQueueReceive(filaTemperatura, &l, portMAX_DELAY);   // dorme ate chegar dado

    Estado estado = calcularEstado(l.temperatura);
    uint32_t novoNivel;
    if (!l.simulacao)           novoNivel = BIT_REAL;    // motor desligado: LEDs apagados
    else if (estado == CRITICO) novoNivel = BIT_VERMELHO;
    else if (estado == ATENCAO) novoNivel = BIT_AMARELO;
    else                        novoNivel = BIT_VERDE;

    bool mudou = (novoNivel != nivelAtual);
    if (mudou) {
      nivelAtual = novoNivel;
      xEventGroupClearBits(grupoNivel, BITS_NIVEL);
      xEventGroupSetBits(grupoNivel, novoNivel | BIT_MUDOU);   // acorda os LEDs
    }

    // Caixa de correio: o Buzzer e o Envio leem sempre a situacao mais nova
    Situacao s = { l.temperatura, estado };
    xQueueOverwrite(caixaSituacao, &s);

    RegistroLog reg = {};
    reg.tipo    = LOG_LEITURA;
    reg.tempoMs = millis();
    reg.leitura = l;
    reg.estado  = estado;
    reg.mudou   = mudou;
    xQueueSend(filaLog, &reg, 0);
  }
}

// ============================================================
//  TAREFA LEDs (prioridade 5 - a MAIS alta)
// ============================================================
void tarefaLeds(void *) {
  for (;;) {
    EventBits_t recebidos = xEventGroupWaitBits(grupoNivel, BIT_MUDOU | BIT_CONFIRMA,
                                                pdTRUE, pdFALSE, portMAX_DELAY);
    if (recebidos & BIT_CONFIRMA) {   // botao aceito: os 3 LEDs piscam juntos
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

// ============================================================
//  TAREFA BUZZER (prioridade 3) - so na simulacao
// ============================================================
void tarefaBuzzer(void *) {
  Situacao s = { NAN, ESTAVEL };
  for (;;) {
    xQueuePeek(caixaSituacao, &s, 0);   // situacao mais nova, sem tirar da caixa
    EventBits_t bits = xEventGroupGetBits(grupoNivel);
    bool silencio = (bits & BIT_REAL) || (bits & BIT_MUDO) || isnan(s.temperatura) ||
                    s.estado == ESTAVEL;
    if (silencio) {
      buzzer(false);
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    uint32_t pausa;
    if (s.estado == CRITICO) {
      pausa = BUZZER_PAUSA_CRIT;
    } else {
      float f = (s.temperatura - LIMITE_ESTAVEL) / (LIMITE_ATENCAO - LIMITE_ESTAVEL);   // 0..1
      pausa = BUZZER_PAUSA_MAX - f * (BUZZER_PAUSA_MAX - BUZZER_PAUSA_MIN);
    }
    buzzer(true);
    vTaskDelay(pdMS_TO_TICKS(BUZZER_BIP_MS));
    buzzer(false);
    vTaskDelay(pdMS_TO_TICKS(pausa));
  }
}

// ============================================================
//  TAREFA ENVIO (prioridade 2, a cada 1 s)
//  Manda "temperatura,ESTADO" pela Serial2 (GPIO16) ao ESP32 central.
// ============================================================
void tarefaEnvio(void *) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  Situacao s;
  for (;;) {
    vTaskDelayUntil(&ultimoDespertar, pdMS_TO_TICKS(PERIODO_ENVIO_MS));
    if (xQueuePeek(caixaSituacao, &s, 0) == pdTRUE && !isnan(s.temperatura)) {
      Serial2.printf("%.1f,%s\n", s.temperatura, NOME_ESTADO[s.estado]);   // ex.: "49.3,ATENCAO"
    }
  }
}

// ============================================================
//  TAREFA LOG (prioridade 1 - a MAIS baixa)
// ============================================================
void tarefaLog(void *) {
  RegistroLog reg;
  for (;;) {
    xQueueReceive(filaLog, &reg, portMAX_DELAY);

    if (reg.tipo == LOG_MENSAGEM) {
      Serial.printf("[%6lu ms] %s\n", (unsigned long)reg.tempoMs, reg.texto);
      continue;
    }
    if (reg.mudou)
      Serial.printf("\n>>> LEDs: %s\n", reg.leitura.simulacao ? NOME_ESTADO[reg.estado]
                                                               : "apagados (modo real)");
    const char *modo = reg.leitura.simulacao ? "SIM " : "REAL";
    if (isnan(reg.leitura.temperatura))
      Serial.printf("[%6lu ms] [%s] SEM LEITURA DO BMP280\n", (unsigned long)reg.tempoMs, modo);
    else
      Serial.printf("[%6lu ms] [%s] Temperatura: %5.1f C -> %s%s\n",
                    (unsigned long)reg.tempoMs, modo, reg.leitura.temperatura,
                    NOME_ESTADO[reg.estado], reg.leitura.pausado ? "  (PAUSADO)" : "");
  }
}

// ============================================================
//  SETUP: hardware, objetos do FreeRTOS e tarefas
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n===== Unidade de monitoramento - FreeRTOS =====");

  pinMode(PINO_LED_VERDE, OUTPUT);
  pinMode(PINO_LED_AMARELO, OUTPUT);
  pinMode(PINO_LED_VERMELHO, OUTPUT);
  pinMode(PINO_BUZZER, OUTPUT);
  buzzer(false);
  pinMode(PINO_BOTAO, INPUT_PULLUP);

  // Teste rapido dos LEDs e do buzzer (antes do FreeRTOS assumir)
  const int leds[] = { PINO_LED_VERDE, PINO_LED_AMARELO, PINO_LED_VERMELHO };
  for (int pino : leds) { digitalWrite(pino, HIGH); delay(300); digitalWrite(pino, LOW); }
  buzzer(true); delay(100); buzzer(false);

  Wire.begin(PINO_SDA, PINO_SCL);
  sensorOk = detectarSensor();
  Serial.println(sensorOk ? "BMP280 encontrado"
                          : "BMP280 NAO encontrado: confira VCC=3V3, GND, SDA=21, SCL=22");

  // Saida para o ESP32 central (so transmite)
  Serial2.begin(BAUD_CENTRAL, SERIAL_8N1, PINO_RX_NAO_USADO, PINO_TX_CENTRAL);

  // 1) Objetos de comunicacao (ANTES das tarefas e da interrupcao)
  filaBotoes      = xQueueCreate(5,  sizeof(uint8_t));
  filaComandos    = xQueueCreate(5,  sizeof(Comando));
  filaTemperatura = xQueueCreate(5,  sizeof(Leitura));
  filaLog         = xQueueCreate(15, sizeof(RegistroLog));
  caixaSituacao   = xQueueCreate(1,  sizeof(Situacao));
  grupoNivel      = xEventGroupCreate();
  configASSERT(filaBotoes && filaComandos && filaTemperatura && filaLog &&
               caixaSituacao && grupoNivel);

  // 2) Interrupcao do botao
  attachInterrupt(digitalPinToInterrupt(PINO_BOTAO), isrBotao, FALLING);

  Serial.println("Botao/m = trocar modo REAL <-> SIMULACAO  (h = ajuda)");

  // 3) Tarefas: funcao, nome, pilha, parametro, prioridade, handle
  xTaskCreate(tarefaLog,         "Log",         3072, nullptr, PRIO_LOG,         nullptr);
  xTaskCreate(tarefaLeds,        "LEDs",        2048, nullptr, PRIO_LEDS,        nullptr);
  xTaskCreate(tarefaControle,    "Controle",    2048, nullptr, PRIO_CONTROLE,    nullptr);
  xTaskCreate(tarefaBuzzer,      "Buzzer",      2048, nullptr, PRIO_BUZZER,      nullptr);
  xTaskCreate(tarefaComandos,    "Comandos",    3072, nullptr, PRIO_COMANDOS,    nullptr);
  xTaskCreate(tarefaTemperatura, "Temperatura", 4096, nullptr, PRIO_TEMPERATURA, nullptr);
  xTaskCreate(tarefaEnvio,       "Envio",       3072, nullptr, PRIO_ENVIO,       nullptr);
}

// O loop() nao e usado: o escalonador do FreeRTOS decide qual tarefa roda.
void loop() {
  vTaskDelete(nullptr);
}
