/*
 * Projeto Integrador: Braço Robótico de 4 GDL com Controle Digital e Supervisório
 * Universidade de Uberaba (UNIUBE) - Robótica e Controle Digital (2026/2)
 * Hardware: Arduino Uno R3 + Módulo PWM PCA9685 + 4x Servos SG90
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Mapeamento de canais PWM no PCA9685
const uint8_t CANAL_GARRA    = 12;
const uint8_t CANAL_BASE     = 13;
const uint8_t CANAL_OMBRO    = 14;
const uint8_t CANAL_COTOVELO = 15;

// Pino de realimentação analógica (cursor do potenciômetro interno da base)
const uint8_t PINO_POT_BASE  = A0;

// Limites de pulso PWM (50 Hz -> 20 ms)
const uint16_t PULSO_MINIMO  = 110; // ~0 graus
const uint16_t PULSO_MAXIMO  = 500; // ~180 graus

// Calibração linear da base (45.0° e 135.0°)
float adcPonto1 = 501.67; // Referência em 45.0°
float adcPonto2 = 212.31; // Referência em 135.0°

// Parâmetros de amostragem, filtro IIR e controlador discreto
const unsigned long AMOSTRA_MS   = 20;   // fs = 50 Hz (Ts = 20 ms)
const unsigned long MOVIMENTO_MS = 1200; // Duração da trajetória Smoothstep
const float ALFA_IIR             = 0.25; // Coeficiente do filtro digital IIR

float spBase       = 90.0;  // Setpoint atual da base (°)
float kpBase       = 0.15;  // Ganho proporcional (ajustável 0.00 a 0.30)
bool  corrigirBase = true;  // Estado da malha fechada externa

// Variáveis de estado dos servos e filtro
float posAtualBase     = 90.0;
float posAtualOmbro    = 45.0;
float posAtualCotovelo = 60.0;
float posAtualGarra    = 45.0;

float adcFiltrado      = 357.0;
float anguloEstimado   = 90.0;
float comandoAplicado  = 90.0;

unsigned long ultimoTempoAmostra = 0;

// Converte ângulo em pulsos PWM e aplica no canal respeitando faixa segura
void moverServo(uint8_t canal, float angulo) {
  float minAng = 0.0, maxAng = 180.0;
  if (canal == CANAL_BASE)     { minAng = 45.0; maxAng = 135.0; }
  if (canal == CANAL_OMBRO)    { minAng = 30.0; maxAng = 80.0;  }
  if (canal == CANAL_COTOVELO) { minAng = 45.0; maxAng = 95.0;  }
  if (canal == CANAL_GARRA)    { minAng = 45.0; maxAng = 120.0; }

  angulo = constrain(angulo, minAng, maxAng);
  uint16_t pulso = (uint16_t)(PULSO_MINIMO + (angulo / 180.0) * (PULSO_MAXIMO - PULSO_MINIMO));
  pwm.setPWM(canal, 0, pulso);
}

// Rotina periódica (50 Hz): aquisição A/D, filtro IIR, calibração e controle P + Feedforward
void atualizarBase() {
  unsigned long agora = millis();
  if (agora - ultimoTempoAmostra < AMOSTRA_MS) return;
  ultimoTempoAmostra = agora;

  int adcBruto = analogRead(PINO_POT_BASE);
  adcFiltrado = adcFiltrado + ALFA_IIR * ((float)adcBruto - adcFiltrado);

  // Reta de calibração linear
  anguloEstimado = 45.0 + ((adcFiltrado - adcPonto1) / (adcPonto2 - adcPonto1)) * 90.0;

  float deltaU = 0.0;
  if (corrigirBase) {
    float erro = spBase - anguloEstimado;
    deltaU = constrain(kpBase * erro, -5.0, 5.0);
  }

  comandoAplicado = constrain(spBase + deltaU, 45.0, 135.0);
  moverServo(CANAL_BASE, comandoAplicado);

  // Telemetria CSV (7 campos) para o Supervisório
  // tempo(ms), ref(0.1°), adc_bruto, ang_medido(0.1°), cmd(0.1°), malha(0/1), adc_filtrado(0.1)
  Serial.print(agora);
  Serial.print(",");
  Serial.print((int)(spBase * 10.0));
  Serial.print(",");
  Serial.print(adcBruto);
  Serial.print(",");
  Serial.print((int)(anguloEstimado * 10.0));
  Serial.print(",");
  Serial.print((int)(comandoAplicado * 10.0));
  Serial.print(",");
  Serial.print(corrigirBase ? 1 : 0);
  Serial.print(",");
  Serial.println((int)(adcFiltrado * 10.0));
}

// Interpolação polinomial cúbica suave (Smoothstep) mantendo a malha ativa
void moverSuavemente(float alvoBase, float alvoOmbro, float alvoCotovelo, float alvoGarra, unsigned long duracaoMs) {
  float iniBase     = posAtualBase;
  float iniOmbro    = posAtualOmbro;
  float iniCotovelo = posAtualCotovelo;
  float iniGarra    = posAtualGarra;

  unsigned long t0 = millis();
  while (true) {
    unsigned long dt = millis() - t0;
    float p = (duracaoMs > 0) ? (float)dt / (float)duracaoMs : 1.0;
    if (p > 1.0) p = 1.0;

    // Polinômio Smoothstep: s(p) = 3p^2 - 2p^3
    float s = 3.0 * p * p - 2.0 * p * p * p;

    spBase           = iniBase     + s * (alvoBase     - iniBase);
    posAtualOmbro    = iniOmbro    + s * (alvoOmbro    - iniOmbro);
    posAtualCotovelo = iniCotovelo + s * (alvoCotovelo - iniCotovelo);
    posAtualGarra    = iniGarra    + s * (alvoGarra    - iniGarra);

    moverServo(CANAL_OMBRO, posAtualOmbro);
    moverServo(CANAL_COTOVELO, posAtualCotovelo);
    moverServo(CANAL_GARRA, posAtualGarra);
    atualizarBase();

    if (p >= 1.0) break;
  }
  posAtualBase = alvoBase;
}

void aguardarComMalha(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    atualizarBase();
  }
}

void posicaoRepouso() {
  moverSuavemente(90.0, 45.0, 60.0, 45.0, MOVIMENTO_MS);
}

// Ciclo autônomo pick-and-place (4 repetições entre Ponto A = 135° e Ponto B = 45°)
void executarCicloPickAndPlace() {
  corrigirBase = true;
  for (int ciclo = 1; ciclo <= 4; ciclo++) {
    // 1. Posicionar Base em 135° (Ponto A) com garra aberta
    moverSuavemente(135.0, 45.0, 60.0, 45.0, MOVIMENTO_MS);
    // 2. Aproximar Ponto A
    moverSuavemente(135.0, 80.0, 95.0, 45.0, MOVIMENTO_MS);
    aguardarComMalha(300);
    // 3. Fechar garra (120°) e elevar
    moverSuavemente(135.0, 80.0, 95.0, 120.0, 500);
    moverSuavemente(135.0, 45.0, 60.0, 120.0, MOVIMENTO_MS);
    // 4. Deslocar Base em malha fechada para 45° (Ponto B)
    moverSuavemente(45.0, 45.0, 60.0, 120.0, MOVIMENTO_MS);
    // 5. Abaixar, abrir garra e retornar ao repouso
    moverSuavemente(45.0, 80.0, 95.0, 120.0, MOVIMENTO_MS);
    aguardarComMalha(300);
    moverSuavemente(45.0, 80.0, 95.0, 45.0, 500);
    moverSuavemente(45.0, 45.0, 60.0, 45.0, MOVIMENTO_MS);
  }
  posicaoRepouso();
}

// Ensaio padronizado de degrau (90° -> 120° por 2,5 s -> 90°)
void executarEnsaioDegrau(bool comCorrecao) {
  corrigirBase = comCorrecao;
  spBase = 90.0;
  aguardarComMalha(1000);
  spBase = 120.0;
  aguardarComMalha(2500);
  spBase = 90.0;
  aguardarComMalha(1000);
}

void calibrarPonto(float anguloRef) {
  corrigirBase = false;
  spBase = anguloRef;
  aguardarComMalha(1500);
  long soma = 0;
  for (int i = 0; i < 30; i++) {
    soma += analogRead(PINO_POT_BASE);
    delay(10);
  }
  float media = soma / 30.0;
  if (anguloRef < 90.0) adcPonto1 = media;
  else                  adcPonto2 = media;
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(50);

  adcFiltrado = (float)analogRead(PINO_POT_BASE);
  posicaoRepouso();
}

void loop() {
  atualizarBase();

  if (Serial.available() > 0) {
    char cmd = Serial.read();
    switch (cmd) {
      case '1': executarCicloPickAndPlace(); break;
      case '2': executarEnsaioDegrau(false); break;
      case '3': executarEnsaioDegrau(true);  break;
      case '4': corrigirBase = !corrigirBase; break;
      case 'a': calibrarPonto(45.0);         break;
      case 'b': calibrarPonto(135.0);        break;
      case 'r': posicaoRepouso();            break;
      case '+': spBase = constrain(spBase + 5.0, 45.0, 135.0); break;
      case '-': spBase = constrain(spBase - 5.0, 45.0, 135.0); break;
      case 'k': kpBase = constrain(kpBase + 0.05, 0.0, 0.30);  break;
      case 'j': kpBase = constrain(kpBase - 0.05, 0.0, 0.30);  break;
      default: break;
    }
  }
}
