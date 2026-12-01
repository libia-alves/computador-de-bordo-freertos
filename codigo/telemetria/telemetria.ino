// ============================================================
//  UNIDADE CENTRAL DE TELEMETRIA - computador de bordo com FreeRTOS
//  ESP32 + GPS NEO-6M + sensor infravermelho (RPM)
//
//  Junta a temperatura recebida da unidade de monitoramento com GPS e RPM
//  e envia o pacote ao painel (Arduino Uno com a tela touch).
//
//  Ligacoes:
//    GPS NEO-6M      TX -> GPIO18, RX -> GPIO19     (Serial2, 115200)
//    Monitoramento   GPIO16 dele -> GPIO32           (Serial1 RX, 9600)
//    Painel (Uno)    GPIO26 -> pino 0 (RX) do Uno    (Serial1 TX, 9600)
//                    pino 12 do Uno -> divisor 5 V/3,3 V -> GPIO25 (pulsos de comando)
//    Sensor IR       saida -> GPIO27
//    GND comum com as outras placas
//
//  Pacote para o painel (10 campos):
//    lat,lon,satelites,velocidade,rpm,temperatura,ESTADO,percurso,x,y
//
//  Comandos do painel, pela largura de um pulso em nivel baixo no GPIO25:
//    ~10 ms GPS | ~20 ms MOTOR | ~30 ms PERC | ~40 ms TUDO | ~50 ms PARAR | ~60 ms ZERAR
//
//  TAREFAS
//    GPS (prio 2, nucleo 1)    : le o GPS e calcula posicao, velocidade e percurso
//    IR (prio 2, nucleo 0)     : converte os pulsos do sensor em RPM a cada 1 s
//    Temp (prio 2, nucleo 0)   : recebe "temperatura,ESTADO" e reenvia o pacote
//    Escuta (prio 2, nucleo 1) : mede os pulsos de comando do painel
//
//  Mudanca em relacao a versao anterior: as tarefas Temp e Escuta rodam em
//  nucleos diferentes e as duas montam e enviam o pacote. Um MUTEX garante
//  que so uma delas faca isso por vez e que a temperatura (String) nunca seja
//  lida enquanto esta sendo trocada.
// ============================================================
#include <Arduino.h>
#include <TinyGPSPlus.h>

const int GPS_RX = 18, GPS_TX = 19; // GPS NEO-6M (Serial2)
const int UNO_TX = 26;              // Envia para o pino 0 (RX) do Arduino Uno
const int PINO_RX_TEMP = 32;        // Recebe do GPIO16 da unidade de monitoramento
const int UNO_CMD_RX = 25;          // Recebe os pulsos de comando do pino 12 do Uno
const int PINO_IR = 27;             // Sensor IR (RPM)
const int PULSOS_POR_VOLTA = 1;

TinyGPSPlus gps;
SemaphoreHandle_t mutexPacote;      // protege a temperatura, o estado e o envio do pacote

volatile unsigned long contadorObjeto = 0, ultimoPulso = 0;
double latReal = 0.0, lonReal = 0.0, latInicio = 0.0, lonInicio = 0.0;
double ultimaLat = 0.0, ultimaLon = 0.0, distTotal = 0.0;
int posX = 0, posY = 0, satReal = 0, rpmReal = 0;
float velReal = 0.0;

String tempRecebida = "0.0";        // so mexer com o mutex pego
String estadoTemp = "ESTAVEL";      // so mexer com o mutex pego
volatile int telaSolicitada = -1;

void IRAM_ATTR detectarObjeto() {
  unsigned long agora = millis();
  if (agora - ultimoPulso > 15) {
    contadorObjeto++;
    ultimoPulso = agora;
  }
}

// Monta e envia o pacote. Quem chama precisa estar com o mutexPacote.
void enviarPacoteAgora() {
  String latStr = (latReal != 0.0) ? String(latReal, 6) : "Buscando...";
  String lonStr = (lonReal != 0.0) ? String(lonReal, 6) : "Buscando...";
  String percStr = (distTotal < 1000.0) ? (String((int)distTotal) + "m") : (String(distTotal / 1000.0, 2) + "km");

  String pacote = latStr + "," + lonStr + "," + String(satReal) + "," +
                  String(velReal, 1) + "," + String(rpmReal) + "," +
                  tempRecebida + "," + estadoTemp + "," + percStr + "," +
                  String(posX) + "," + String(posY);

  Serial1.println(pacote);
  Serial.println("Enviado Tela -> " + pacote);
}

void taskGPS(void *pvParameters) {
  double somaLat = 0.0, somaLon = 0.0;
  int amostras = 0;
  for (;;) {
    while (Serial2.available() > 0) gps.encode(Serial2.read());
    if (gps.satellites.isValid()) satReal = gps.satellites.value();

    if (gps.location.isValid() && gps.location.isUpdated() && satReal >= 4 && gps.hdop.hdop() < 2.5) {
      somaLat += gps.location.lat();
      somaLon += gps.location.lng();
      if (++amostras >= 3) {               // media de 3 leituras para reduzir o ruido
        latReal = somaLat / 3.0;
        lonReal = somaLon / 3.0;
        velReal = gps.speed.kmph();
        somaLat = somaLon = 0.0;
        amostras = 0;

        if (latInicio == 0.0) {
          latInicio = ultimaLat = latReal;
          lonInicio = ultimaLon = lonReal;
        } else {
          double trecho = TinyGPSPlus::distanceBetween(ultimaLat, ultimaLon, latReal, lonReal);
          if (trecho >= 1.5 && trecho < 50.0) {
            distTotal += trecho;
            ultimaLat = latReal;
            ultimaLon = lonReal;
          }
          posY = (int)((latReal - latInicio) * 111320.0);
          posX = (int)((lonReal - lonInicio) * 111320.0 * cos(radians(latInicio)));
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void taskIR(void *pvParameters) {
  for (;;) {
    noInterrupts();
    unsigned long vezes = contadorObjeto;
    contadorObjeto = 0;
    interrupts();
    rpmReal = (vezes * 60) / PULSOS_POR_VOLTA;
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// Serial1: RX no GPIO32 (temperatura) e TX no GPIO26 (painel)
void taskRecebeTemp(void *pvParameters) {
  String linha = "";
  for (;;) {
    while (Serial1.available() > 0) {
      char c = Serial1.read();
      if (c == '\n') {
        linha.trim();
        int sep = linha.indexOf(',');
        if (sep > 0) {
          xSemaphoreTake(mutexPacote, portMAX_DELAY);
          tempRecebida = linha.substring(0, sep);
          estadoTemp = linha.substring(sep + 1);
          Serial.println("Temperatura OK -> " + tempRecebida + " | " + estadoTemp);

          // Alerta: no estado CRITICO o painel abre a tela MOTOR sozinho
          if (estadoTemp == "CRITICO" && telaSolicitada == -1) {
            telaSolicitada = 1;
          }
          // Com uma tela aberta, cada temperatura nova ja vai para o painel
          if (telaSolicitada >= 0) {
            enviarPacoteAgora();
          }
          xSemaphoreGive(mutexPacote);
        }
        linha = "";
      } else if (c != '\r') linha += c;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Le os comandos pela largura do pulso no GPIO25 (a Serial1 ja esta ocupada)
void taskEscutaPedidos(void *pvParameters) {
  pinMode(UNO_CMD_RX, INPUT_PULLUP);
  for (;;) {
    unsigned long duracao = pulseIn(UNO_CMD_RX, LOW, 50000); // espera ate 50 ms
    if (duracao > 5000) {                                    // pulso valido (> 5 ms)
      int ms = duracao / 1000;
      if (ms >= 8 && ms <= 14)       telaSolicitada = 0;   // ~10 ms = GPS
      else if (ms >= 18 && ms <= 24) telaSolicitada = 1;   // ~20 ms = MOTOR
      else if (ms >= 28 && ms <= 34) telaSolicitada = 2;   // ~30 ms = PERC
      else if (ms >= 38 && ms <= 44) telaSolicitada = 3;   // ~40 ms = TUDO
      else if (ms >= 48 && ms <= 54) telaSolicitada = -1;  // ~50 ms = PARAR
      else if (ms >= 58 && ms <= 65) {                     // ~60 ms = ZERAR
        distTotal = 0.0; posX = posY = 0;
        latInicio = ultimaLat = latReal;
        lonInicio = ultimaLon = lonReal;
      }

      Serial.printf("Toque recebido (%dms) -> Tela: %d\n", ms, telaSolicitada);
      if (telaSolicitada >= 0) {
        vTaskDelay(pdMS_TO_TICKS(250));
        xSemaphoreTake(mutexPacote, portMAX_DELAY);
        enviarPacoteAgora();
        xSemaphoreGive(mutexPacote);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);

  // Serial1: RX no GPIO32 (monitoramento), TX no GPIO26 (painel)
  Serial1.begin(9600, SERIAL_8N1, PINO_RX_TEMP, UNO_TX);

  mutexPacote = xSemaphoreCreateMutex();
  configASSERT(mutexPacote);

  pinMode(PINO_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PINO_IR), detectarObjeto, FALLING);

  xTaskCreatePinnedToCore(taskGPS, "GPS", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskIR, "IR", 2048, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(taskRecebeTemp, "Temp", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(taskEscutaPedidos, "Escuta", 4096, NULL, 2, NULL, 1);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
