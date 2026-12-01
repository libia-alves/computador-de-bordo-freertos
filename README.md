# Computador de bordo para telemetria agrícola com FreeRTOS

Computador de bordo para máquinas agrícolas (tratores, colheitadeiras, pulverizadores) que reúne a **temperatura do motor**, a **posição e a velocidade pelo GPS**, a **distância percorrida** e a **rotação do motor** em um painel com tela sensível ao toque, e **avisa o operador** quando a temperatura se aproxima de valores críticos.

Projeto da disciplina de Microcontroladores — IFMT, 2026. Professor: Rui Fanaia.

![Sistema completo montado](imagens/foto_sistema_completo.png)

## Como funciona

O sistema é formado por três placas ligadas por comunicação serial:

| Unidade | Placa | Função |
| --- | --- | --- |
| Monitoramento | ESP32 (Wemos D1 R32) com FreeRTOS | Lê a temperatura no BMP280 ou simula, acende os LEDs e o buzzer e envia a temperatura e o estado |
| Telemetria (central) | ESP32 DevKit V1 com FreeRTOS | Lê o GPS NEO-6M e o sensor infravermelho de rotação, recebe a temperatura e monta o pacote de dados |
| Painel | Arduino Uno + tela TFT 2,4" touch | Mostra as telas GPS, MOTOR, PERC (mapa do percurso) e TUDO |

![Ligações entre as placas](imagens/diagrama_sistema.png)

### Estados da temperatura

| Temperatura | Estado | LED | Buzzer (simulação) | No painel |
| --- | --- | --- | --- | --- |
| Até 35 °C | ESTAVEL | Verde | Em silêncio | Temperatura em verde |
| 36 a 60 °C | ATENCAO | Amarelo | Bipes cada vez mais rápidos | Temperatura em amarelo |
| Acima de 60 °C | CRITICO | Vermelho | Bipe quase contínuo | Temperatura em vermelho e a tela MOTOR abre sozinha |

Um **botão** alterna entre dois modos:

- **Modo real** (ao ligar): temperatura lida do BMP280. Motor desligado: LEDs e buzzer apagados.
- **Modo simulação**: a temperatura sobe de 20 °C a 120 °C, 10 segundos em cada faixa, para testar os alertas.

## Por que FreeRTOS

Em um Arduino comum, tudo roda em um único `loop()`, uma coisa de cada vez. Com o FreeRTOS, cada função é uma **tarefa independente com prioridade**, e o escalonador sempre executa primeiro a mais urgente. Assim o alerta ao operador nunca espera o resto do programa.

### Tarefas da unidade de monitoramento

| Tarefa | Prioridade | Função |
| --- | --- | --- |
| LEDs | 5 (maior) | Acende o LED do estado atual |
| Controle | 4 | Classifica a temperatura em ESTAVEL, ATENCAO ou CRITICO |
| Comandos | 3 | Traduz o botão e as teclas do monitor serial em comandos |
| Buzzer | 3 | Bipa mais rápido quanto mais perto do crítico |
| Temperatura | 2 | Lê o BMP280 ou gera a simulação, a cada 1 s |
| Envio | 2 | Envia `temperatura,ESTADO` ao ESP32 central a cada 1 s |
| Log | 1 (menor) | Única tarefa que escreve no monitor serial |

### Tarefas do ESP32 central

| Tarefa | Prioridade | Núcleo | Função |
| --- | --- | --- | --- |
| Temperatura | 2 | 0 | Recebe a temperatura e o estado e envia o pacote ao painel |
| GPS | 2 | 1 | Calcula posição, velocidade e percurso |
| Rotação | 2 | 0 | Converte os pulsos do sensor infravermelho em RPM |
| Escuta | 2 | 1 | Mede o pulso de comando enviado pelo painel |

Mecanismos do FreeRTOS usados: **filas**, **grupo de eventos**, **caixa de correio** (`xQueueOverwrite` / `xQueuePeek`), **mutex** e **interrupções** (botão e sensor infravermelho).

## Ligações

**ESP32 de monitoramento**

| Pino | Ligado em |
| --- | --- |
| GPIO21 / GPIO22 | SDA / SCL do BMP280 (VCC no 3V3) |
| GPIO25, 26, 27 | LEDs verde, amarelo e vermelho (resistor de 220 Ω cada) |
| GPIO19 | Botão (o outro lado no GND) |
| GPIO18 | Buzzer ativo |
| GPIO16 | GPIO32 do ESP32 central |

**ESP32 central**

| Pino | Ligado em |
| --- | --- |
| GPIO18 / GPIO19 | TX / RX do GPS NEO-6M |
| GPIO27 | Saída do sensor infravermelho |
| GPIO32 | GPIO16 do ESP32 de monitoramento (temperatura e estado, 9600 baud) |
| GPIO26 | Pino 0 (RX) do Arduino Uno (pacote de dados, 9600 baud) |
| GPIO25 | Pino 12 do Uno, **por divisor de tensão** (1 kΩ + 2 kΩ, de 5 V para 3,3 V) |

**GND comum** entre as três placas.

![Esquema elétrico da unidade de monitoramento](imagens/esquema_eletrico.png)

## Comunicação entre as placas

| Ligação | Mensagem | Exemplo |
| --- | --- | --- |
| Monitoramento → central | Temperatura e estado, a cada 1 s | `49.3,ATENCAO` |
| Painel → central | Pulso em nível baixo: 10 ms GPS, 20 ms MOTOR, 30 ms PERC, 40 ms TUDO, 50 ms parar, 60 ms zerar | pulso de 20 ms |
| Central → painel | lat, lon, satélites, velocidade, RPM, temperatura, estado, percurso, x, y | `-15.601234,-56.097412,8,12.4,1800,49.3,ATENCAO,350m,120,-45` |

## Como gravar

Na Arduino IDE, abra cada pasta de `codigo/` como um sketch, escolha a placa e a porta COM e carregue:

| Pasta | Placa na IDE | Bibliotecas |
| --- | --- | --- |
| `codigo/monitoramento` | ESP32 Dev Module | Adafruit BMP280 Library |
| `codigo/telemetria` | ESP32 Dev Module | TinyGPSPlus |
| `codigo/painel` | Arduino Uno | MCUFRIEND_kbv, Adafruit GFX, TouchScreen |

> Para gravar o Arduino Uno, desligue o fio do pino 0 (ele é usado pela gravação USB).

## Simulação no Wokwi

A pasta `simulacao_wokwi/` reproduz o sistema completo no simulador [Wokwi](https://wokwi.com), em **um único ESP32** com dez tarefas. Como o Wokwi não tem todos os componentes, alguns foram substituídos:

| Protótipo | Na simulação |
| --- | --- |
| BMP280 | Sensor NTC (clique nele para mudar a temperatura) |
| GPS NEO-6M | Frases NMEA geradas pelo programa (um trator andando em faixas) |
| Sensor infravermelho | Botão: cada toque é uma volta |
| Arduino Uno + tela | Tela ILI9341 com toque capacitivo |

Para rodar: crie um projeto ESP32 em [wokwi.com](https://wokwi.com/projects/new/esp32), cole o conteúdo de `sketch.ino` e `diagram.json` nas abas de mesmo nome, adicione as bibliotecas de `libraries.txt` pelo Library Manager e clique em Play.

![Simulação no Wokwi](imagens/simulacao_completa.png)

## Relatório

O relatório completo, nas normas da ABNT, está em `relatorio/` (Word e PDF).

## Estrutura do repositório

```
codigo/
  monitoramento/monitoramento.ino   ESP32 de monitoramento (7 tarefas)
  telemetria/telemetria.ino         ESP32 central (4 tarefas + mutex)
  painel/painel.ino                 Arduino Uno com a tela touch
simulacao_wokwi/                    sistema completo no Wokwi
relatorio/                          relatório ABNT (.docx e .pdf)
imagens/                            foto, diagramas e simulação
```

## Autores

- Libia Canhete Alves e Cruz
- [Integrante 2]
- [Integrante 3]
