# Braço Robótico de 4 Graus de Liberdade com Controle Digital e Supervisório

Projeto integrador das disciplinas de **Robótica** e **Controle Digital** dos cursos de Engenharia de Computação e Engenharia de Controle e Automação da **Universidade de Uberaba (UNIUBE – 2026/2)**.

## Visão Geral
O sistema consiste em um manipulador didático de 4 graus de liberdade construído em MDF de 3 mm e acionado por quatro servomotores **SG90 (180°)** via módulo PWM **PCA9685** (barramento I²C) comandado por um **Arduino Uno R3**. 

Na junta da base, a posição angular é realimentada diretamente pelo cursor do potenciômetro interno do servomotor (pino analógico `A0`), filtrada digitalmente por um filtro recursivo **IIR de 1ª ordem (α = 0,25)** a **50 Hz ($T_s = 20\text{ ms}$)** e controlada por uma malha externa proporcional com *feedforward* ($K_p = 0,15$). A operação e o monitoramento em tempo real são realizados por um **sistema supervisório em PC** via comunicação serial (`115200 bps`).

## Estrutura do Repositório
* `braco_robotico_n2.ino`: Firmware embarcado para Arduino Uno R3 (controle digital, filtro IIR, cinemática e máquina de estados).
* `supervisorio.py`: Interface supervisória em Python para monitoramento em tempo real das 4 curvas, ajuste de SP/Kp e disparo de ciclos.
* `README.md`: Documentação técnica, pinagem e protocolo de comandos.

## Arquitetura e Pinagem
* **Microcontrolador:** Arduino Uno R3
* **Driver PWM:** Módulo PCA9685 (Endereço I²C `0x40`, frequência `50 Hz`)
  * `SDA` → Pino `A4` | `SCL` → Pino `A5`
  * **Canal 12:** Garra ($\theta_4$)
  * **Canal 13:** Base ($\theta_1$ – malha fechada)
  * **Canal 14:** Ombro ($\theta_2$)
  * **Canal 15:** Cotovelo ($\theta_3$)
* **Sensor de Posição (Base):** Derivação do cursor do potenciômetro interno do SG90 ligada ao pino `A0`
* **Alimentação:** Fonte externa `5 V CC` dedicada ao borne `V+` do PCA9685 (com `GND` interligado ao Arduino)

## Comandos Seriais (115200 bps)

| Comando | Ação |
| :---: | :--- |
| `1` | Inicia o ciclo autônomo de *pick-and-place* (4 repetições entre Ponto A = 135° e Ponto B = 45°) |
| `2` | Executa ensaio de degrau (90° → 120° → 90°) **sem** correção externa (malha aberta) |
| `3` | Executa ensaio de degrau (90° → 120° → 90°) **com** correção proporcional ($K_p$) |
| `4` | Habilita ou desabilita a malha fechada externa |
| `a` / `b` | Calibra os extremos de referência (45° e 135°) |
| `r` | Retorna o manipulador à posição de repouso |
| `+` / `-` | Ajusta o *Setpoint* (SP) em ± 5° |
| `k` / `j` | Ajusta o ganho proporcional ($K_p$) em ± 0,05 |

## Equipe
* Pércio Campos da Silva Júnior
* Victor dos Reis Fonseca
* João Victor Silva Arantes
* Marlos Rodovalho Borges
* Victor Felipe Oliveira Silva

**Orientador:** Prof. Cleiton Silvano Goulart
