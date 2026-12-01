// ============================================================
//  UNIDADE DE PAINEL - Arduino Uno + tela touch TFT 2,4" (MCUFRIEND)
//  Mostra os dados enviados pelo ESP32 central e pede a tela escolhida.
//
//  Ligacoes com o ESP32 central:
//    pino 0 (RX)  <- GPIO26 do ESP32 (pacote de dados, 9600 baud)
//    pino 12      -> divisor de tensao (5 V -> 3,3 V) -> GPIO25 do ESP32
//                    (comando por largura de pulso: 10 ms GPS, 20 MOTOR,
//                     30 PERC, 40 TUDO, 50 PARAR, 60 ZERAR)
//    GND          -  GND do ESP32
//  Desligue o fio do pino 0 para gravar o Uno pelo USB.
//
//  Pacote recebido: lat,lon,sat,vel,rpm,temp,ESTADO,percurso,x,y
//  A temperatura aparece na cor do estado (ESTAVEL verde, ATENCAO amarelo,
//  CRITICO vermelho). No estado CRITICO, se a tela estiver em espera,
//  a tela MOTOR abre sozinha (alerta).
// ============================================================
#include <MCUFRIEND_kbv.h>
#include <Adafruit_GFX.h>
#include <TouchScreen.h>

MCUFRIEND_kbv tft;
const int PINO_CMD_ESP = 12; // D12 envia pulso para o D25 do ESP32 central

const int XP = 6, XM = A2, YP = A1, YM = 7;
const int TS_LEFT = 907, TS_RT = 136, TS_TOP = 942, TS_BOT = 139;
TouchScreen ts = TouchScreen(XP, YP, XM, YM, 300);

#define FUNDO    0x0841
#define CARD     0x18E3
#define BORDA    0x39E7
#define GRADE    0x1926
#define BRANCO   0xFFFF
#define CIANO    0x07FF
#define VERDE    0x07E0
#define AMARELO  0xFFE0
#define VERMELHO 0xF800

int telaAtual = -1;
bool redesenharFundo = true, aguardando = false;
String lat = "--", lon = "--", sat = "0", vel = "0", rpm = "0", temp = "0.0", estado = "ESTAVEL", perc = "0m";
String linha = "";

int16_t *rotaX;
int16_t *rotaY;
int totalPontos = 0;

void enviarComandoPulso(int ms) {
  digitalWrite(PINO_CMD_ESP, LOW);
  delay(ms);
  digitalWrite(PINO_CMD_ESP, HIGH);
}

void setup() {
  Serial.begin(9600);
  pinMode(PINO_CMD_ESP, OUTPUT);
  digitalWrite(PINO_CMD_ESP, HIGH);

  rotaX = (int16_t*) malloc(45 * sizeof(int16_t));
  rotaY = (int16_t*) malloc(45 * sizeof(int16_t));

  uint16_t ID = tft.readID();
  if (ID == 0xD3D3) ID = 0x9481;
  tft.begin(ID);
  tft.setRotation(1);
  tft.fillScreen(FUNDO);
}

void desenharMapa() {
  tft.fillRect(10, 37, 170, 143, FUNDO);
  for (int gx = 44; gx < 180; gx += 34) tft.drawFastVLine(gx, 37, 143, GRADE);
  for (int gy = 72; gy < 180; gy += 35) tft.drawFastHLine(10, gy, 170, GRADE);
  if (totalPontos == 0) {
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(35, 102); tft.print("Aguardando movimento");
    return;
  }
  int minX = *rotaX, maxX = *rotaX, minY = *rotaY, maxY = *rotaY;
  for (int i = 1; i < totalPontos; i++) {
    int vx = *(rotaX + i), vy = *(rotaY + i);
    if (vx < minX) minX = vx;
    if (vx > maxX) maxX = vx;
    if (vy < minY) minY = vy;
    if (vy > maxY) maxY = vy;
  }
  int centroX = (minX + maxX) / 2, centroY = (minY + maxY) / 2;
  float escala = min(140.0 / max(maxX - minX, 20), 115.0 / max(maxY - minY, 20));
  for (int i = 1; i < totalPontos; i++) {
    tft.drawLine(95 + (*(rotaX + i - 1) - centroX) * escala, 108 - (*(rotaY + i - 1) - centroY) * escala,
                 95 + (*(rotaX + i) - centroX) * escala, 108 - (*(rotaY + i) - centroY) * escala, VERDE);
  }
  tft.fillCircle(95 + (*rotaX - centroX) * escala, 108 - (*rotaY - centroY) * escala, 3, AMARELO);
  tft.fillCircle(95 + (*(rotaX + totalPontos - 1) - centroX) * escala, 108 - (*(rotaY + totalPontos - 1) - centroY) * escala, 4, VERMELHO);
}

void atualizarValores() {
  uint16_t corEst = (estado == "CRITICO") ? VERMELHO : ((estado == "ATENCAO") ? AMARELO : VERDE);
  if (telaAtual == 0) {
    tft.fillRect(18, 60, 285, 55, FUNDO); tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(20, 62); tft.print("LAT: " + lat);
    tft.setCursor(20, 90); tft.print("LON: " + lon);
    tft.fillRect(18, 150, 130, 25, FUNDO); tft.setTextColor(BRANCO);
    tft.setCursor(20, 152); tft.print(vel + " km/h");
    tft.fillRect(173, 150, 130, 25, FUNDO); tft.setTextColor(CIANO);
    tft.setCursor(175, 152); tft.print(sat + " ativos");
  } else if (telaAtual == 1) {
    int r = rpm.toInt();
    uint16_t corR = (r > 5000) ? VERMELHO : ((r > 3500) ? AMARELO : VERDE);
    tft.fillRect(18, 58, 285, 55, FUNDO); tft.setTextSize(3); tft.setTextColor(corR);
    tft.setCursor(20, 58); tft.print(rpm + " RPM");
    tft.drawRect(20, 92, 280, 16, BRANCO);
    tft.fillRect(22, 94, map(constrain(r, 0, 7000), 0, 7000, 0, 280), 12, corR);

    tft.fillRect(18, 148, 285, 28, FUNDO); tft.setTextSize(3); tft.setTextColor(corEst);
    tft.setCursor(20, 148); tft.print(temp + "C");
    tft.setTextSize(2); tft.setCursor(175, 152); tft.print(estado);
  } else if (telaAtual == 2) {
    desenharMapa();
    tft.fillRect(195, 54, 112, 24, FUNDO); tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(198, 56); tft.print(perc);
    tft.fillRect(195, 94, 112, 22, FUNDO); tft.setTextColor(CIANO);
    tft.setCursor(198, 96); tft.print(vel + "km/h");
  } else if (telaAtual == 3) {
    tft.setTextSize(1); tft.fillRect(14, 55, 136, 45, FUNDO); tft.setTextColor(VERDE);
    tft.setCursor(15, 58); tft.print("LAT: " + lat); tft.setCursor(15, 73); tft.print("LON: " + lon);
    tft.setTextColor(AMARELO); tft.setCursor(15, 88); tft.print("VEL: " + vel + " km/h");
    tft.fillRect(170, 55, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(CIANO);
    tft.setCursor(171, 65); tft.print(rpm); tft.setTextSize(1); tft.setCursor(171, 88); tft.print("RPM");
    tft.fillRect(14, 133, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(corEst);
    tft.setCursor(15, 140); tft.print(temp + " C");
    tft.setTextSize(1); tft.setCursor(15, 165); tft.print(estado);
    tft.fillRect(170, 133, 136, 45, FUNDO); tft.setTextSize(2); tft.setTextColor(VERDE);
    tft.setCursor(171, 145); tft.print(perc);
    tft.setTextSize(1); tft.setTextColor(BRANCO); tft.setCursor(171, 165); tft.print("SAT: " + sat);
  }
}
void desenharBotao(int i, String txt) {
  int x = i * 80;
  tft.fillRect(x + 2, 194, 76, 44, (telaAtual == i) ? CIANO : CARD);
  tft.drawRect(x + 2, 194, 76, 44, BORDA);
  tft.setTextColor((telaAtual == i) ? FUNDO : BRANCO); tft.setTextSize(2);
  tft.setCursor(x + (80 - (txt.length() * 12)) / 2, 209); tft.print(txt);
}

void desenharBase() {
  tft.fillScreen(FUNDO);
  tft.fillRect(0, 0, 320, 28, CARD); tft.drawFastHLine(0, 28, 320, CIANO);
  tft.setTextColor(CIANO); tft.setTextSize(2); tft.setCursor(10, 6);
  if (telaAtual == -1) {
    tft.print("SISTEMA EM ESPERA");
    tft.drawRoundRect(20, 55, 280, 110, 10, BORDA);
    tft.setTextColor(BRANCO); tft.setCursor(45, 85); tft.print("Toque em um botao");
    tft.setCursor(45, 115); tft.print("abaixo para ler");
  } else if (telaAtual == 0) {
    tft.print("COORDENADAS GPS");
    tft.drawRoundRect(10, 38, 300, 85, 8, BORDA);
    tft.drawRoundRect(10, 130, 145, 52, 8, BORDA); tft.drawRoundRect(165, 130, 145, 52, 8, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(20, 45); tft.print("POSICAO GEOGRAFICA");
    tft.setCursor(20, 137); tft.print("VELOCIDADE"); tft.setCursor(175, 137); tft.print("SATELITES");
  } else if (telaAtual == 1) {
    tft.print("TELEMETRIA MOTOR");
    tft.drawRoundRect(10, 38, 300, 82, 8, BORDA); tft.drawRoundRect(10, 128, 300, 54, 8, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(20, 45); tft.print("ROTACAO DO MOTOR (RPM)"); tft.setCursor(20, 135); tft.print("TEMPERATURA E STATUS");
  } else if (telaAtual == 2) {
    tft.print("MAPA DO PERCURSO");
    tft.drawRect(8, 35, 174, 147, CIANO); tft.drawRoundRect(190, 35, 122, 85, 6, BORDA);
    tft.setTextSize(1); tft.setTextColor(AMARELO);
    tft.setCursor(198, 42); tft.print("DISTANCIA"); tft.setCursor(198, 82); tft.print("VELOCIDADE");
    tft.fillRoundRect(190, 128, 122, 54, 6, VERMELHO);
    tft.setTextColor(BRANCO); tft.setTextSize(2); tft.setCursor(220, 147); tft.print("ZERAR");
  } else if (telaAtual == 3) {
    tft.print("PAINEL GERAL");
    tft.drawRoundRect(8, 35, 148, 72, 6, BORDA); tft.drawRoundRect(164, 35, 148, 72, 6, BORDA);
    tft.drawRoundRect(8, 113, 148, 72, 6, BORDA); tft.drawRoundRect(164, 113, 148, 72, 6, BORDA);
    tft.setTextSize(1); tft.setTextColor(CIANO);
    tft.setCursor(15, 41); tft.print("COORDENADAS"); tft.setCursor(171, 41); tft.print("MOTOR (RPM)");
    tft.setCursor(15, 119); tft.print("TEMPERATURA"); tft.setCursor(171, 119); tft.print("PERCURSO");
  }
  if (telaAtual >= 0 && aguardando) {
    tft.fillRect(30, 80, 260, 40, FUNDO);
    tft.setTextColor(AMARELO); tft.setTextSize(2); tft.setCursor(45, 92); tft.print("Consultando ESP32...");
  }
  desenharBotao(0, "GPS");
  desenharBotao(1, "MOTOR");
  desenharBotao(2, "PERC");
  desenharBotao(3, "TUDO");
}

void processarLinha(String dados) {
  dados.trim();
  int c1 = dados.indexOf(',');
  int c2 = dados.indexOf(',', c1 + 1);
  int c3 = dados.indexOf(',', c2 + 1);
  int c4 = dados.indexOf(',', c3 + 1);
  int c5 = dados.indexOf(',', c4 + 1);
  int c6 = dados.indexOf(',', c5 + 1);
  int c7 = dados.indexOf(',', c6 + 1);
  int c8 = dados.indexOf(',', c7 + 1);
  int c9 = dados.indexOf(',', c8 + 1);
  if (c9 == -1) return;

  lat = dados.substring(0, c1);
  lon = dados.substring(c1 + 1, c2);
  sat = dados.substring(c2 + 1, c3);
  vel = dados.substring(c3 + 1, c4);
  rpm = dados.substring(c4 + 1, c5);
  temp = dados.substring(c5 + 1, c6);
  estado = dados.substring(c6 + 1, c7);
  perc = dados.substring(c7 + 1, c8);
  int rx = dados.substring(c8 + 1, c9).toInt();
  int ry = dados.substring(c9 + 1).toInt();

  if (estado == "CRITICO" && telaAtual == -1) { telaAtual = 1; redesenharFundo = true; }
  if (lat != "Buscando..." && (totalPontos == 0 || abs(rx - *(rotaX + totalPontos - 1)) >= 2 || abs(ry - *(rotaY + totalPontos - 1)) >= 2)) {
    if (totalPontos >= 45) {
      for (int i = 0; i < 22; i++) { *(rotaX + i) = *(rotaX + (i * 2)); *(rotaY + i) = *(rotaY + (i * 2)); }
      totalPontos = 22;
    }
    *(rotaX + totalPontos) = rx;
    *(rotaY + totalPontos) = ry;
    totalPontos++;
  }
  if (telaAtual >= 0) {
    if (aguardando) { aguardando = false; desenharBase(); }
    atualizarValores();
  }
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') { processarLinha(linha); linha = ""; }
    else if (c != '\r') linha += c;
  }
  if (redesenharFundo) {
    desenharBase();
    if (telaAtual >= 0 && !aguardando) atualizarValores();
    redesenharFundo = false;
  }
  TSPoint p = ts.getPoint();
  pinMode(XM, OUTPUT); pinMode(YP, OUTPUT);
  if (p.z > 200 && p.z < 1000) {
    int x = map(p.y, TS_LEFT, TS_RT, 0, 320);
    int y = map(p.x, TS_TOP, TS_BOT, 0, 240);
    if (y >= 190) {
      telaAtual = (x < 80) ? 0 : ((x < 160) ? 1 : ((x < 240) ? 2 : 3));
      aguardando = true; redesenharFundo = true;
      enviarComandoPulso((telaAtual + 1) * 10);
      delay(200);
    } else if (telaAtual == 2 && x >= 190 && x <= 310 && y >= 130 && y <= 180) {
      perc = "0m"; totalPontos = 0;
      enviarComandoPulso(60);
      redesenharFundo = true;
      delay(300);
    } else if (y <= 30 && telaAtual != -1) {
      telaAtual = -1; redesenharFundo = true;
      enviarComandoPulso(50);
      delay(200);
    }
  }
}
