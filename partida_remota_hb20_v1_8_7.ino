#include <avr/wdt.h>
#include <stdint.h>

/* Guarda o status do reset para análise posterior, se necessário */
uint8_t mcusr_mirror __attribute__ ((section (".noinit")));

/* Assinatura mágica em RAM .noinit para Hot-Restart (sobrevive a reset WDT/BOD, mas apaga ao cortar bateria/fusível) */
uint16_t ASSINATURA_HOT_RESET __attribute__ ((section (".noinit")));
uint8_t  ESTADO_CTO_NOINIT    __attribute__ ((section (".noinit")));
uint8_t  DETECT_PARTIDA       __attribute__ ((section (".noinit")));

/* Função que roda imediatamente na inicialização (seção .init3) */
void get_mcusr(void) __attribute__((naked)) __attribute__((section(".init3")));
void get_mcusr(void)
{
  mcusr_mirror = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

#include <EEPROM.h>
//#include <RCSwitch.h>

// ================================================================================
//  "ATUALIZAÇÃO" 24/12/2026 - VERSÃO 1.8.7 DEFINITIVA (TRAVA + SETA BLINDADA)
//  ATENÇÃO: ESTA É A VERSÃO DEFINITIVA A SER SEMPRE CONSIDERADA COMO BASE ÚNICA.
// ================================================================================
// ARQUITETURA FAIL-SAFE & HOT-RESTART OEM + BARRAMENTO DE FALHA NO LED A5
//********************************************************************************
// MÓDULO JÁ EM FUNCIONAMENTO COM WDT ON ATIVADO POR FUSE. BLINDAGEM ANTITRAVAMENTOS
// ESCRITO 0 NO BIT 4 DO HFUSE (0xC7), ATIVANDO WDT ON.
// COM ESSE RECURSO ATIVADO, SE HOUVER ALGUM TRAVAMENTO DO SISTEMA,
// WDT RESTAURA TUDO E DEVOLVE A ESTABILIDADE DO SISTEMA
// FUSE BOD ATIVADO EM 2.7V (efuse = 0xFD) | CLOCK INTERNO 4 MHz (MiniCore)

/***************************************************************
 * PROJETO: Partida Remota Integrada – Hyundai HB20
 *
 * AUTOR:
 * Antonio Valmir da Silva Moraes
 *
 * INÍCIO DE OPERAÇÃO:
 * 18/12/2025
 *
 * EVOLUÇÃO v1.8.7 DEFINITIVA (ANTI-ATROPELO TRAVA+SETA + ESTABILIDADE v1.8.6):
 * 1. VALIDAÇÃO OBRIGATÓRIA DE TRAVA + SETA PARA PARTIDA (ZERO ATROPELO):
 *    - Removido qualquer atalho de partida sem seta. Todo pulso de SENS_TRAVA
 *      exige confirmação real de SENS_SETA em SENSOR_SETA() para armar
 *      LIBERA_PARTIDA = 1 e SIN_TRAVA = 1, bloqueando 100% repiques mecânicos
 *      ou ruídos do atuador de porta.
 *    - Mantida exigência de EST_SENS_DESTRAVA == LOW e carência de 200ms.
 * 2. ESTABILIDADE E LIMPEZA DE ESTADO DA v1.8.6 PRESERVADAS:
 *    - Limpeza completa de estado residual do pino Trava ao fim dos 200ms.
 *    - Imunidade da linha SENS_CONTATO (pino 10) após acionamento remoto,
 *      impedindo falso travamento de TRAVA_PARTIDA = 1.
 *    - Proteção rígida no SUPERVISOR_WDT() para sinais simultâneos Trava/Destrava.
 * 3. DESLIGAMENTO LONGO E PROTEÇÕES OEM INTACTAS:
 *    - Espera de seta de 3.500ms no desligamento, janela de 10.000ms (XDT),
 *      rearme de 2.500ms, corte de 80ms em CONTATO1 antes do arranque,
 *      Hot-Restart (.noinit 0xA55A) e Watchdog (WDT).
 ***************************************************************/

#define SENS_TRAVA 9
#define SINAL_RESPOSTA A5
#define BIPE_BUZINA 11
#define SENS_CONTATO 10
#define SENS_DESTRAVA A4
#define SENS_SETA 7
#define SENS_NEUTRO 6
#define ARRANQUE 12
#define CONTATO 8
#define EMBREAGEM 13
#define CONTATO1 4

uint8_t EST_SENS_TRAVA = 0;
uint8_t ESTANT_SENS_TRAVA = 0;

uint8_t EST_SENS_TRAVA1 = 0;
uint8_t ESTANT_SENS_TRAVA1 = 0;

long LIGAR_DESLIGAR_BIPE = 0;
uint8_t AT_LIGAR_DESLIGAR_BIPE = 0;

unsigned long ATUALIZACAO = 0;

uint8_t EST_SENS_DESTRAVA = 0;
uint8_t ESTANT_SENS_DESTRAVA = 0;

uint8_t EST_SENS_DESTRAVA1 = 0;
uint8_t ESTANT_SENS_DESTRAVA1 = 0;

uint8_t EST_SENS_DESTRAVA2 = 0;
uint8_t ESTANT_SENS_DESTRAVA2 = 0;

uint8_t ESTANT_SENS_NEUTRO = 0;

uint8_t SETA_PENDENTE_DESTRAVA = 0;
uint8_t SETA_PENDENTE_DESTRAVA1 = 0;
uint8_t SETA_PENDENTE_TRAVA = 0;

uint8_t EST_SENS_SETA = 0;
uint8_t ESTANT_SENS_SETA = 0;
uint8_t EST_SENS_SETA3 = 0;
uint8_t ESTANT_SENS_SETA3 = 0;

uint8_t EST_SENS_SETA4 = 0;
uint8_t ESTANT_SENS_SETA4 = 0;

uint8_t SETA_PENDENTE_DESTRAVA3 = 0;
uint8_t FLAG_SENS_SETA_DT_ATRASO = 0;

uint8_t SETA_PENDENTE_TRAVA3 = 0;
uint8_t FLAG_SENS_SETA_TR_ATRASO = 0;

uint8_t AUX_BOT_IN_DT = 0;
uint8_t BOT_IN_DT = 0;
uint8_t AUX_BOT_IN_TR = 0;
uint8_t BOT_IN_TR = 0;

static unsigned long TEMPO_ZERA_G_SEN_DT = 0;
static unsigned long TEMPO_ZERA_G_SEN_TR = 0;

uint8_t EST_SENS_SETA1 = 0;
uint8_t ESTANT_SENS_SETA1 = 0;

uint8_t EST_SENS_SETA2 = 0;
uint8_t ESTANT_SENS_SETA2 = 0;

uint8_t EST_SENS_CONTATO = 0;
uint8_t ESTANT_CONTATO = 0;

uint8_t FLAG_TRAVA_SETA = 0;
unsigned int TIMER_TRAVA_SETA = 0;
static unsigned long TEMPO_TIMER_TRAVA_SETA = 0;

uint8_t FLAG_DESTRAVA_SETA = 0;
static unsigned long TEMPO_TIMER_DESTRAVA_SETA = 0;
unsigned int TIMER_DESTRAVA_SETA = 0;

uint8_t FLAG_DESTRAVA_SETA1 = 0;
static unsigned long TEMPO_TIMER_DESTRAVA_SETA1 = 0;
unsigned int TIMER_DESTRAVA_SETA1 = 0;

uint8_t SIN_DESTRAVA = 0;
uint8_t SIN_TRAVA = 0;
uint8_t SIN_SETA = 0;
unsigned long TEMPO_ARRANQUE = 0;
static unsigned long TEMPO_ESPERA_PARTIDA = 0;
unsigned long ESPERA_PARTIDA = 0;
int LIGAR_ESPERA_PARTIDA = 0;
uint8_t PAUSA_PARTIDA = 0;
uint8_t REST_LIGAR_ESPERA_PARTIDA = 0;
static unsigned long TEMPO_SINAL_RESPOSTA = 0;
uint8_t ATIVA_SINAL_RESPOSTA = 0;

uint8_t ESTADO_CONTATO = 0;
uint8_t AUXIAR_MODO_CHAVE = 0;
uint8_t ESTADO_ARRANQUE = 0;
uint8_t BLOQUEIO_ARRANQUE = 1;
uint8_t AUX_DESLIGAR = 0;
uint8_t INT_EMBREAGEM = 0;

uint8_t TRAVA_PARTIDA = 1;
uint8_t ATIVA_ARRANQUE = 0;
uint8_t LIBERA_PARTIDA = 0;
uint8_t TRAVA_PARTIDA1 = 1;

static unsigned long TEMPO_MODO_CHAVE = 0;
uint8_t ATIVA_MODO_CHAVE = 0;
uint8_t MODO_CHAVE = 0;

unsigned long ZERA_SIN_DESTRAVA = 0;
static unsigned long TEMPO_SIN_DESTAVA = 0;
unsigned long ZERA_SIN_TRAVA = 0;
static unsigned long TEMPO_SIN_TAVA = 0;

unsigned long ZERA_ATIVA_DES_BIPE = 0;
static unsigned long TEMPO_VELOC_BIPE = 0;

static unsigned long TEMPO_FREQ_BIPE = 0;
static unsigned long TEMPO_ZERA_ATIVA_DES_BIPE = 0;
unsigned long ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = 0;
static unsigned long TEMPO_ESPERA_SEM_PARTIDA = 0;
uint8_t LIBERA_LIGAR_DESLIGAR_BIPE = 0;

uint8_t XDT = 0;
uint8_t XTR = 0;
uint8_t XLI = 0;
uint8_t XTB = 0;
uint8_t XTB1 = 0;
uint8_t XTST = 0;
uint8_t XTS_TR = 0;
uint8_t XBIPAR = 0;
uint8_t XTRF = 0;
static unsigned long ZERA_G_SEN_T = 0;

uint8_t ATIVA_CONTA_CLIQUE = 0;

uint8_t LIBERA_IGNICAO = 0;
static unsigned long TEMPO_ZERA_LIBERA_IGNICAO = 0;
unsigned long ZERA_LIBERA_IGNICAO = 0;
unsigned long BIPAR = 0;
unsigned long QUANT_BIPAR = 0;
uint8_t ATIVA_BIPE = 0;
uint16_t VELOCIDADE_BIPE = 100;
uint8_t LIGA_DESL_BUZINA = 0;
uint8_t NUM_BIPE = 0;
uint8_t FALHA_BUZINA = 0;

long CONTA_CLIQUE = 0;

uint8_t MARCHA_DETECT = 0;
static unsigned long TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = 0;
unsigned long CORTE_BIPE = 0;
unsigned long DELAY_PARTIDA = 0;
unsigned long DEBOUNCE_SENSOR = 0;
unsigned long DEBOUNCE_SENSOR_SETA = 0;
unsigned long TEMPO_JANELAS = 0;

// Bloqueio de carência fiel de 200 ms após ligar a ignição ou rearmar janela
bool BLOQUEIA_TRAVA_SETA = false;
unsigned long TEMPO_BLOQUEIO_CONTATO = 0;
bool LIMPAR_ESTADO_TRAVA = false;

// Barramento único de falha crítica ligado ao LED A5 (dispara reset WDT em 400 ms)
bool ERRO_CRITICO_LED = false;

// Registro temporal exclusivo para sincronia telecomando + seta
unsigned long ULTIMO_PULSO_SETA_MS = 0;
uint8_t ULTIMA_LEITURA_SETA_RT = HIGH;

// Debounce de SENS_CONTATO contra ruído de chicote/relé
uint8_t EST_CONTATO_FILTRADO = LOW;
uint8_t ESTANT_CONTATO_FILTRADO = LOW;
unsigned long T_DEBOUNCE_CONTATO = 0;

void setup() {
  MCUSR = 0;
  wdt_disable();

  AT_LIGAR_DESLIGAR_BIPE = EEPROM.read(5);
  ERRO_CRITICO_LED = false;

  pinMode(ARRANQUE, OUTPUT);
  pinMode(CONTATO, OUTPUT);
  pinMode(SENS_TRAVA, INPUT_PULLUP);
  pinMode(SENS_DESTRAVA, INPUT_PULLUP);
  pinMode(SENS_CONTATO, INPUT_PULLUP);
  pinMode(SENS_NEUTRO, INPUT_PULLUP);
  pinMode(SENS_SETA, INPUT_PULLUP);
  pinMode(EMBREAGEM, OUTPUT);
  pinMode(BIPE_BUZINA, OUTPUT);
  pinMode(SINAL_RESPOSTA, OUTPUT);
  pinMode(CONTATO1, OUTPUT);

  uint8_t raw_contato_boot = digitalRead(SENS_CONTATO);
  EST_CONTATO_FILTRADO = raw_contato_boot;
  ESTANT_CONTATO_FILTRADO = raw_contato_boot;
  ESTANT_CONTATO = raw_contato_boot;

  // Só religa se a assinatura 0xA55A sobreviveu na RAM .noinit (reset rápido sem corte de energia)
  if (ASSINATURA_HOT_RESET == 0xA55A && ESTADO_CTO_NOINIT == HIGH) {
    ESTADO_CONTATO = HIGH;
    digitalWrite(CONTATO, HIGH);
    digitalWrite(CONTATO1, HIGH);
    ESTANT_CONTATO = HIGH;
    TEMPO_ESPERA_SEM_PARTIDA = millis();
    TRAVA_PARTIDA = 0;
  } else {
    ASSINATURA_HOT_RESET = 0x0000;
    ESTADO_CTO_NOINIT    = LOW;
    DETECT_PARTIDA       = 0;
    ESTADO_CONTATO       = LOW;
    digitalWrite(CONTATO, LOW);
    digitalWrite(CONTATO1, LOW);
  }

  digitalWrite(EMBREAGEM, LOW);
  digitalWrite(ARRANQUE, LOW);
  digitalWrite(BIPE_BUZINA, LOW);
  digitalWrite(SINAL_RESPOSTA, LOW);

  wdt_enable(WDTO_1S);
}

void loop() {
  SUPERVISOR_WDT();
  DESLIGA_POR_INOPERANCIA();

  if (ESTADO_CONTATO == LOW) {
    digitalWrite(CONTATO1, LOW);
    BLOQUEIA_TRAVA_SETA = false;
  }
  //teste_reset();

  uint8_t SETA_RT_ATUAL = digitalRead(SENS_SETA);
  if (SETA_RT_ATUAL == LOW && ULTIMA_LEITURA_SETA_RT == HIGH) {
    ULTIMO_PULSO_SETA_MS = millis();
  }
  ULTIMA_LEITURA_SETA_RT = SETA_RT_ATUAL;

  JANELAS_TEMPORAIS();
  BIPE();

  // Ao encerrar a carência de 200 ms, limpa qualquer estado residual do pino Trava
  // e garante TRAVA_PARTIDA = 0 para o próximo comando válido (Trava + Seta).
  if (BLOQUEIA_TRAVA_SETA == true && ESTADO_CONTATO == HIGH && millis() - TEMPO_BLOQUEIO_CONTATO >= 200) {
    BLOQUEIA_TRAVA_SETA = false;
    TRAVA_PARTIDA = 0;
    SIN_TRAVA = 0;
    LIBERA_PARTIDA = 0;
    FLAG_TRAVA_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    EST_SENS_TRAVA = LOW;
    ESTANT_SENS_TRAVA = LOW;
    LIMPAR_ESTADO_TRAVA = true;
  }

  // Debounce calibrado em 30 ms (idêntico à v1.7.8 aprovada)
  if (millis() - DEBOUNCE_SENSOR >= 30) {
    DEBOUNCE_SENSOR = millis();
    SENSORES();
    SENSOR_SETA();
  }

  EVENTOS_LIGAR_DESLIGAR_IGNICAO();
  PARITIDA();
  ALTERNAR_MODO_CHAVE();
  RESPOSTS_SIN_TRAVA_DESTRAVA();
  TRAVA_IN_MARCHA();

  BOT_EXTRA_PROG();
}

void PARITIDA() {
  static unsigned long T_TEMPO_ARRANQUE = 0;
  static unsigned long T_SOLTO_REARME = 0;
  static bool CONTATO1_CORTADO = false;

  // Garante limpeza das flags internas caso o contato tenha sido desligado
  if (ESTADO_CONTATO == LOW) {
    CONTATO1_CORTADO = false;
    T_TEMPO_ARRANQUE = 0;
  }

  // 1. Gatilho inicial da partida:
  // Exige LIBERA_PARTIDA == 1 e SIN_TRAVA == 1 (validados obrigatoriamente por Trava + Seta)
  if (ATIVA_ARRANQUE == 0 && !CONTATO1_CORTADO && LIBERA_PARTIDA == 1 && TRAVA_PARTIDA == 0 && PAUSA_PARTIDA == 1 && ESTADO_CONTATO == HIGH && EST_SENS_DESTRAVA == LOW) {
    if (SIN_TRAVA == 1) {
      digitalWrite(CONTATO1, LOW);
      T_TEMPO_ARRANQUE = millis();
      CONTATO1_CORTADO = true;
      ATIVA_ARRANQUE = 1;
      TRAVA_PARTIDA1 = 0;
      BLOQUEIO_ARRANQUE = 0;
    }
  }

  // 2. Rearme isolado da janela de 20s com 1 clique no Destrava (quando PAUSA_PARTIDA expirou)
  // Aguarda 2500ms (2,5s) APÓS soltar o botão Destrava (EST_SENS_DESTRAVA == LOW)
  // para dar folga total entre o 1º e o 2º pulso longo no desligamento.
  if (ESTADO_CONTATO == HIGH && PAUSA_PARTIDA == 0 && SIN_DESTRAVA == 1 && AUX_DESLIGAR == 1) {
    if (EST_SENS_DESTRAVA == HIGH || T_SOLTO_REARME == 0) {
      T_SOLTO_REARME = millis();
    } else if (millis() - T_SOLTO_REARME >= 2500) {
      REST_LIGAR_ESPERA_PARTIDA = 0;
      LIGAR_ESPERA_PARTIDA = 1;
      PAUSA_PARTIDA = 1;
      TEMPO_ESPERA_PARTIDA = millis();
      AUX_DESLIGAR = 0;
      SIN_DESTRAVA = 0;
      XDT = 0;
      TEMPO_SIN_DESTAVA = 0;
      T_SOLTO_REARME = 0;

      SIN_TRAVA = 0;
      XTR = 0;
      TEMPO_SIN_TAVA = 0;
      FLAG_TRAVA_SETA = 0;
      SETA_PENDENTE_TRAVA = 0;
      LIBERA_PARTIDA = 0;
      TRAVA_PARTIDA = 1;
      BLOQUEIA_TRAVA_SETA = true;
      TEMPO_BLOQUEIO_CONTATO = millis();
    }
  } else {
    T_SOLTO_REARME = 0;
  }

  // 3. Execução blindada:
  // Só entra após CONTATO1 já ter sido cortado (CONTATO1_CORTADO == true)
  // e respeita rigorosamente os 800ms antes de energizar ARRANQUE e EMBREAGEM.
  if (TRAVA_PARTIDA1 == 0 && BLOQUEIO_ARRANQUE == 0 && ATIVA_ARRANQUE == 1 && CONTATO1_CORTADO) {
    if (ESTADO_ARRANQUE == LOW && (millis() - T_TEMPO_ARRANQUE >= 800)) {
      digitalWrite(ARRANQUE, HIGH);
      ESTADO_ARRANQUE = HIGH;
      digitalWrite(EMBREAGEM, HIGH);
    }

    if (ESTADO_ARRANQUE == HIGH && (millis() - T_TEMPO_ARRANQUE >= 10000)) {
      digitalWrite(ARRANQUE, LOW);

      if (ESTADO_CONTATO == HIGH) {
        digitalWrite(CONTATO1, HIGH);
      }

      digitalWrite(EMBREAGEM, LOW);

      ESTADO_ARRANQUE = LOW;
      if (AT_LIGAR_DESLIGAR_BIPE == 1) {
        CHAMA_BIPE(1, 50);
      }

      LIBERA_PARTIDA = 0;
      TRAVA_PARTIDA = 1;
      TRAVA_PARTIDA1 = 1;
      BLOQUEIO_ARRANQUE = 1;
      ATIVA_ARRANQUE = 0;
      CONTATO1_CORTADO = false;
      SIN_DESTRAVA = 0;
      XDT = 0;
      TEMPO_SIN_DESTAVA = 0;

      SIN_TRAVA = 0;
      PAUSA_PARTIDA = 0;
      LIGAR_ESPERA_PARTIDA = 0;
      REST_LIGAR_ESPERA_PARTIDA = 1;
      XTR = 0;
      TEMPO_SIN_TAVA = 0;
      T_TEMPO_ARRANQUE = 0;
    }
  }
}

void SENSORES() {
  static unsigned long T_SOLTURA_DT = 0;
  static bool BLOQUEIO_REP_DT = false;

  static unsigned long T_SOLTURA_TR = 0;
  static bool BLOQUEIO_REP_TR = false;

  if (LIMPAR_ESTADO_TRAVA) {
    BLOQUEIO_REP_TR = false;
    T_SOLTURA_TR = 0;
    EST_SENS_TRAVA = LOW;
    ESTANT_SENS_TRAVA = LOW;
    LIMPAR_ESTADO_TRAVA = false;
  }

  uint8_t LEITURA_DT_RAW = digitalRead(SENS_DESTRAVA);
  uint8_t LEITURA_TR_RAW = digitalRead(SENS_TRAVA);
  uint8_t LEITURA_SETA_NOW = digitalRead(SENS_SETA);

  if (LEITURA_DT_RAW == HIGH) {
    EST_SENS_DESTRAVA = HIGH;
    BLOQUEIO_REP_DT = true;
    T_SOLTURA_DT = millis();
  } else {
    if (BLOQUEIO_REP_DT) {
      if (millis() - T_SOLTURA_DT >= 30) {
        BLOQUEIO_REP_DT = false;
        EST_SENS_DESTRAVA = LOW;
      } else {
        EST_SENS_DESTRAVA = HIGH;
      }
    } else {
      EST_SENS_DESTRAVA = LOW;
    }
  }

  if (LEITURA_TR_RAW == HIGH) {
    EST_SENS_TRAVA = HIGH;
    BLOQUEIO_REP_TR = true;
    T_SOLTURA_TR = millis();
  } else {
    if (BLOQUEIO_REP_TR) {
      if (millis() - T_SOLTURA_TR >= 30) {
        BLOQUEIO_REP_TR = false;
        EST_SENS_TRAVA = LOW;
      } else {
        EST_SENS_TRAVA = HIGH;
      }
    } else {
      EST_SENS_TRAVA = LOW;
    }
  }

  // Borda única de subida do Destrava para este ciclo
  bool CLIQUE_DESTRAVA = (EST_SENS_DESTRAVA == HIGH && ESTANT_SENS_DESTRAVA == LOW);
  ESTANT_SENS_DESTRAVA = EST_SENS_DESTRAVA;

  //===========================>SENSOR DESTRAVA PARA LIGAR<=====================================
  if (CLIQUE_DESTRAVA && ESTADO_CONTATO == LOW && LIBERA_IGNICAO == 1) {
    FLAG_TRAVA_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    SETA_PENDENTE_DESTRAVA = 0;
    FLAG_DESTRAVA_SETA = 1;
    TEMPO_TIMER_DESTRAVA_SETA = millis();
    TIMER_DESTRAVA_SETA = 0;

    // Aceita seta já ativa ou ocorrida até 40ms antes; descarta seta velha de comando anterior
    if (LEITURA_SETA_NOW == LOW || (ULTIMO_PULSO_SETA_MS > 0 && millis() - ULTIMO_PULSO_SETA_MS <= 40)) {
      SETA_PENDENTE_DESTRAVA = 1;
    }
    ULTIMO_PULSO_SETA_MS = 0;
  }

  if (SIN_DESTRAVA > 2) {
    SIN_DESTRAVA = 0;
  }

  //========================>SENSOR DESTRAVA PARA DESLIGAR<====================================
  // Janela de 250ms para seta antecipada evita perda de pulso quando ESTADO_CONTATO == HIGH
  if (CLIQUE_DESTRAVA && ESTADO_CONTATO == HIGH) {
    FLAG_TRAVA_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    TIMER_DESTRAVA_SETA1 = 0;
    SETA_PENDENTE_DESTRAVA1 = 0;
    FLAG_DESTRAVA_SETA1 = 1;
    TEMPO_TIMER_DESTRAVA_SETA1 = millis();

    if (LEITURA_SETA_NOW == LOW || (ULTIMO_PULSO_SETA_MS > 0 && millis() - ULTIMO_PULSO_SETA_MS <= 250)) {
      SETA_PENDENTE_DESTRAVA1 = 1;
    }
    ULTIMO_PULSO_SETA_MS = 0;
  }

  //==============>SENSOR TRAVA<=================================================================
  // Blindagem total contra atropelo: exige EST_SENS_DESTRAVA == LOW, fim dos 200ms de carência
  // e confirmação obrigatória de seta via FLAG_TRAVA_SETA = 1 -> SENSOR_SETA().
  if (EST_SENS_DESTRAVA == LOW && BLOQUEIA_TRAVA_SETA == false && FLAG_DESTRAVA_SETA1 == 0) {
    if (EST_SENS_TRAVA == HIGH && ESTANT_SENS_TRAVA == LOW && SIN_SETA == 0) {
      SETA_PENDENTE_TRAVA = 0;
      FLAG_TRAVA_SETA = 1;
      TEMPO_TIMER_TRAVA_SETA = millis();
      TIMER_TRAVA_SETA = 0;

      if (LEITURA_SETA_NOW == LOW || (ULTIMO_PULSO_SETA_MS > 0 && millis() - ULTIMO_PULSO_SETA_MS <= 60)) {
        SETA_PENDENTE_TRAVA = 1;
      }
      ULTIMO_PULSO_SETA_MS = 0;
    }
  }
  ESTANT_SENS_TRAVA = EST_SENS_TRAVA;

  if (SIN_TRAVA > 1) {
    SIN_TRAVA = 0;
  }

  // Debounce de SENS_CONTATO (60 ms) contra ruído elétrico
  uint8_t CONTATO_RAW = digitalRead(SENS_CONTATO);
  if (CONTATO_RAW != EST_CONTATO_FILTRADO) {
    if (T_DEBOUNCE_CONTATO == 0) {
      T_DEBOUNCE_CONTATO = millis();
    } else if (millis() - T_DEBOUNCE_CONTATO >= 60) {
      EST_CONTATO_FILTRADO = CONTATO_RAW;
      T_DEBOUNCE_CONTATO = 0;
    }
  } else {
    T_DEBOUNCE_CONTATO = 0;
  }

  // Quando a ignição foi ligada remotamente (ESTADO_CONTATO == HIGH), nunca permite
  // que a oscilação ou estabilização tardia de SENS_CONTATO sete TRAVA_PARTIDA = 1.
  if (ESTADO_CONTATO == HIGH && BLOQUEIA_TRAVA_SETA == false) {
    TRAVA_PARTIDA = 0;
  }

  if (EST_CONTATO_FILTRADO == LOW && ESTADO_CONTATO == HIGH && BLOQUEIA_TRAVA_SETA == false) {
    ATIVA_MODO_CHAVE = 0;
  }

  EST_SENS_CONTATO = EST_CONTATO_FILTRADO;
  if (EST_SENS_CONTATO == HIGH && ESTANT_CONTATO == LOW) {
    if (ESTADO_CONTATO == HIGH && BLOQUEIA_TRAVA_SETA == false) {
      ATIVA_MODO_CHAVE = 1;
      AUXIAR_MODO_CHAVE = 1;
      TEMPO_MODO_CHAVE = millis();
      MODO_CHAVE = 0;
    }
  }
  ESTANT_CONTATO = EST_SENS_CONTATO;
}

void SENSOR_SETA() {
  uint8_t LEITURA_SETA_ATUAL = digitalRead(SENS_SETA);
  // Retenção de 150ms (idêntica à v1.7.8 aprovada)
  bool BORDA_SETA = (ULTIMO_PULSO_SETA_MS > 0 && millis() - ULTIMO_PULSO_SETA_MS <= 150) ||
                    (LEITURA_SETA_ATUAL == LOW && ESTANT_SENS_SETA == HIGH);

  if (FLAG_TRAVA_SETA == 1 && FLAG_DESTRAVA_SETA1 == 0 && (BORDA_SETA || SETA_PENDENTE_TRAVA == 1)) {
    ULTIMO_PULSO_SETA_MS = 0;
    SETA_PENDENTE_TRAVA = 0;
    FLAG_TRAVA_SETA = 0;
    TEMPO_TIMER_TRAVA_SETA = 0;

    XTR = 1;
    TEMPO_SIN_TAVA = millis();
    SIN_TRAVA++;

    ZERA_SIN_TRAVA = 0;
    ZERA_SIN_DESTRAVA = 0;
    SIN_DESTRAVA = 0;
    XDT = 0;
    TEMPO_SIN_DESTAVA = 0;
    AUX_DESLIGAR = 0;

    if (ESTADO_CONTATO == LOW) {
      LIBERA_IGNICAO = 1;
      XLI = 1;
      TEMPO_ZERA_LIBERA_IGNICAO = millis();
    }

    if (ESTADO_CONTATO == HIGH) {
      LIBERA_PARTIDA = 1;
    }
  }

  if (FLAG_DESTRAVA_SETA == 1 && (BORDA_SETA || SETA_PENDENTE_DESTRAVA == 1)) {
    ULTIMO_PULSO_SETA_MS = 0;
    MARCHA_DETECT = 1;
    SETA_PENDENTE_DESTRAVA = 0;
    FLAG_DESTRAVA_SETA = 0;
    TEMPO_TIMER_DESTRAVA_SETA = 0;

    XDT = 1;
    SIN_DESTRAVA++;
    ZERA_SIN_DESTRAVA = 0;
    TEMPO_ZERA_LIBERA_IGNICAO = millis();
    MODO_CHAVE = 0;
    ATIVA_MODO_CHAVE = 0;
    TRAVA_PARTIDA1 = 1;
    ATIVA_SINAL_RESPOSTA = 1;
    AUX_DESLIGAR = 0;
    ESPERA_PARTIDA = 0;
  }

  if (FLAG_DESTRAVA_SETA1 == 1 && (BORDA_SETA || SETA_PENDENTE_DESTRAVA1 == 1)) {
    ULTIMO_PULSO_SETA_MS = 0;
    SETA_PENDENTE_DESTRAVA1 = 0;
    FLAG_DESTRAVA_SETA1 = 0;
    TEMPO_TIMER_DESTRAVA_SETA1 = 0;

    XDT = 1;
    SIN_DESTRAVA++;
    ZERA_SIN_DESTRAVA = 0;
    MODO_CHAVE = 0;
    ATIVA_MODO_CHAVE = 0;
    AUX_DESLIGAR = 1;
  }

  ESTANT_SENS_SETA = LEITURA_SETA_ATUAL;
}

void JANELAS_TEMPORAIS() {
  // Janela do Destrava ampliada para 10.000 ms (10s) para suportar 2 pulsos bem longos consecutivos
  if (XDT == 1 && TEMPO_SIN_DESTAVA == 0) {
    TEMPO_SIN_DESTAVA = millis();
  }
  if (XDT == 1 && millis() - TEMPO_SIN_DESTAVA >= 10000) {
    ZERA_SIN_DESTRAVA = 0;
    ZERA_SIN_TRAVA = 0;
    XDT = 0;
    SIN_DESTRAVA = 0;
    AUX_DESLIGAR = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    NUM_BIPE = 0;
    TEMPO_SIN_DESTAVA = 0;
  }

  // Janela da Trava calibrada em 6.000 ms (6s)
  if (XTR == 1 && TEMPO_SIN_TAVA == 0) {
    TEMPO_SIN_TAVA = millis();
  }
  if (XTR == 1 && millis() - TEMPO_SIN_TAVA > 6000) {
    SIN_TRAVA = 0;
    XTR = 0;
    ZERA_SIN_TRAVA = 0;
    TEMPO_SIN_TAVA = 0;
  }

  if (XTB == 1 && TEMPO_ZERA_ATIVA_DES_BIPE == 0) {
    TEMPO_ZERA_ATIVA_DES_BIPE = millis();
  }
  if (XTB == 1 && millis() - TEMPO_ZERA_ATIVA_DES_BIPE >= 10000) {
    XTB = 0;
    LIGAR_DESLIGAR_BIPE = 0;
    TEMPO_ZERA_ATIVA_DES_BIPE = 0;
    BOT_IN_TR = 0;
    AUX_BOT_IN_TR = 0;
    FLAG_SENS_SETA_TR_ATRASO = 0;
    SETA_PENDENTE_TRAVA3 = 0;
  }

  if (XTB1 == 1 && TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE == 0) {
    TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = millis();
  }
  if (XTB1 == 1 && millis() - TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE >= 10000) {
    XTB1 = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    BOT_IN_DT = 0;
    AUX_BOT_IN_DT = 0;
    SETA_PENDENTE_DESTRAVA3 = 0;
    FLAG_SENS_SETA_DT_ATRASO = 0;
    TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = 0;
  }

  // Sincronia Trava + Seta ampliada para 1.000 ms (1s)
  if (FLAG_TRAVA_SETA == 1 && TEMPO_TIMER_TRAVA_SETA == 0) {
    TEMPO_TIMER_TRAVA_SETA = millis();
  }
  if (FLAG_TRAVA_SETA == 1 && millis() - TEMPO_TIMER_TRAVA_SETA >= 1000) {
    FLAG_TRAVA_SETA = 0;
    SIN_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    TEMPO_TIMER_TRAVA_SETA = 0;
  }
  if (FLAG_TRAVA_SETA == 0) {
    SETA_PENDENTE_TRAVA = 0;
  }

  // Sincronia Destrava + Seta (contato desligado) ampliada para 1.200 ms (1,2s)
  if (FLAG_DESTRAVA_SETA == 1 && TEMPO_TIMER_DESTRAVA_SETA == 0) {
    TEMPO_TIMER_DESTRAVA_SETA = millis();
  }
  if (FLAG_DESTRAVA_SETA == 1 && millis() - TEMPO_TIMER_DESTRAVA_SETA >= 1200) {
    FLAG_DESTRAVA_SETA = 0;
    TIMER_DESTRAVA_SETA = 0;
    TEMPO_TIMER_DESTRAVA_SETA = 0;
  }
  if (FLAG_DESTRAVA_SETA == 0) {
    SETA_PENDENTE_DESTRAVA = 0;
  }

  // Sincronia Destrava + Seta (contato ligado) ampliada para 3.500 ms (3,5s)
  // Garante captura da seta mesmo quando o usuário segura o pulso longo por 2~3 segundos antes da seta piscar.
  if (FLAG_DESTRAVA_SETA1 == 1 && TEMPO_TIMER_DESTRAVA_SETA1 == 0) {
    TEMPO_TIMER_DESTRAVA_SETA1 = millis();
  }
  if (FLAG_DESTRAVA_SETA1 == 1 && millis() - TEMPO_TIMER_DESTRAVA_SETA1 >= 3500) {
    FLAG_DESTRAVA_SETA1 = 0;
    TIMER_DESTRAVA_SETA1 = 0;
    TEMPO_TIMER_DESTRAVA_SETA1 = 0;
  }
  if (FLAG_DESTRAVA_SETA1 == 0) {
    SETA_PENDENTE_DESTRAVA1 = 0;
  }

  // Guarda-chuva de Permissão de Ignição ampliado para 16.000 ms (16s)
  if (XLI == 1 && TEMPO_ZERA_LIBERA_IGNICAO == 0) {
    TEMPO_ZERA_LIBERA_IGNICAO = millis();
  }
  if (XLI == 1 && millis() - TEMPO_ZERA_LIBERA_IGNICAO >= 16000) {
    LIBERA_IGNICAO = 0;
    XLI = 0;
    TEMPO_ZERA_LIBERA_IGNICAO = 0;
  }

  if (ESTADO_CONTATO == HIGH && LIGAR_ESPERA_PARTIDA == 1 && TEMPO_ESPERA_PARTIDA == 0) {
    TEMPO_ESPERA_PARTIDA = millis();
  }
  if (ESTADO_CONTATO == HIGH && LIGAR_ESPERA_PARTIDA == 1 && millis() - TEMPO_ESPERA_PARTIDA >= 20000) {
    ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 1;
    PAUSA_PARTIDA = 0;
    TEMPO_ESPERA_PARTIDA = 0;
  }
}

void EVENTOS_LIGAR_DESLIGAR_IGNICAO() {
  if (SIN_DESTRAVA == 2 && ESTADO_CONTATO == LOW && LIBERA_IGNICAO == 1) {
    BLOQUEIA_TRAVA_SETA = true;
    TEMPO_BLOQUEIO_CONTATO = millis();
    BLOQUEIO_ARRANQUE = 1;
    DETECT_PARTIDA = 0;
    TEMPO_ESPERA_SEM_PARTIDA = millis();

    digitalWrite(EMBREAGEM, LOW);
    ASSINATURA_HOT_RESET = 0xA55A;
    ESTADO_CTO_NOINIT    = HIGH;
    digitalWrite(CONTATO, HIGH);
    ESTADO_CONTATO = HIGH;
    digitalWrite(CONTATO1, HIGH);
    ESTANT_CONTATO = HIGH;

    ULTIMO_PULSO_SETA_MS = 0;
    SIN_TRAVA = 0;
    SIN_DESTRAVA = 0;
    XDT = 0;
    TEMPO_SIN_DESTAVA = 0;
    XTR = 0;
    TEMPO_SIN_TAVA = 0;
    FLAG_TRAVA_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;
    TEMPO_ARRANQUE = 0;
    TRAVA_PARTIDA1 = 1;

    if (AT_LIGAR_DESLIGAR_BIPE == 1) {
      CHAMA_BIPE(1, 80);
    }
    digitalWrite(ARRANQUE, LOW);
    LIGAR_ESPERA_PARTIDA = 1;
    TEMPO_ESPERA_PARTIDA = millis();
    PAUSA_PARTIDA = 1;
  }

  if (SIN_DESTRAVA == 2 && ESTADO_CONTATO == HIGH && AUX_DESLIGAR == 1) {
    BLOQUEIA_TRAVA_SETA = false;
    BLOQUEIO_ARRANQUE = 1;

    if (ESTADO_CONTATO == LOW) {
      digitalWrite(CONTATO1, LOW);
    }
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;
    TRAVA_PARTIDA1 = 1;
    ATIVA_ARRANQUE = 0;
    ESTADO_ARRANQUE = LOW;
    TEMPO_ARRANQUE = 0;
    ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 0;
    PAUSA_PARTIDA = 0;
    SIN_TRAVA = 0;
    SIN_DESTRAVA = 0;
    XDT = 0;
    TEMPO_SIN_DESTAVA = 0;
    AUX_DESLIGAR = 0;
    DETECT_PARTIDA = 0;

    ATIVA_BIPE = 0;
    QUANT_BIPAR = 0;
    LIGA_DESL_BUZINA = 0;
    digitalWrite(BIPE_BUZINA, LOW);

    digitalWrite(EMBREAGEM, LOW);
    ASSINATURA_HOT_RESET = 0x0000;
    ESTADO_CTO_NOINIT    = LOW;
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    digitalWrite(CONTATO1, LOW);
    digitalWrite(ARRANQUE, LOW);
    LIGAR_DESLIGAR_BIPE = 0;
    ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 0;
  }
}

void BIPE() {
  if (LIGAR_DESLIGAR_BIPE >= 3) {
    LIGAR_DESLIGAR_BIPE = 0;
    TEMPO_FREQ_BIPE = millis();
    AT_LIGAR_DESLIGAR_BIPE = !AT_LIGAR_DESLIGAR_BIPE;
    EEPROM.update(5, AT_LIGAR_DESLIGAR_BIPE);

    if (AT_LIGAR_DESLIGAR_BIPE == 1) {
      CHAMA_BIPE(1, 80);
    } else {
      CHAMA_BIPE(2, 80);
    }
  }

  if (ATIVA_BIPE == 1 && TEMPO_FREQ_BIPE == 0) {
    TEMPO_FREQ_BIPE = millis();
    LIGA_DESL_BUZINA = 0;
    digitalWrite(BIPE_BUZINA, LOW);
  }

  if (ATIVA_BIPE == 1 && millis() - TEMPO_FREQ_BIPE >= VELOCIDADE_BIPE) {
    TEMPO_FREQ_BIPE = millis();
    LIGA_DESL_BUZINA = !LIGA_DESL_BUZINA;
    digitalWrite(BIPE_BUZINA, LIGA_DESL_BUZINA);

    if (LIGA_DESL_BUZINA == 0) {
      if (NUM_BIPE > 0) NUM_BIPE--;

      if (NUM_BIPE == 0) {
        ATIVA_BIPE = 0;
        TEMPO_FREQ_BIPE = 0;
        VELOCIDADE_BIPE = 100;
        digitalWrite(BIPE_BUZINA, LOW);
      }
    }
  }

  if (ATIVA_BIPE == 0) {
    VELOCIDADE_BIPE = 100;
  }
}

void ALTERNAR_MODO_CHAVE() {
  if (ATIVA_MODO_CHAVE == 1 && ESTADO_CONTATO == HIGH && AUXIAR_MODO_CHAVE == 1 && TEMPO_MODO_CHAVE == 0) {
    TEMPO_MODO_CHAVE = millis();
  }

  if (ATIVA_MODO_CHAVE == 1 && ESTADO_CONTATO == HIGH && AUXIAR_MODO_CHAVE == 1 && millis() - TEMPO_MODO_CHAVE >= 500) {
    MODO_CHAVE = 0;
    ATIVA_MODO_CHAVE = 0;
    AUXIAR_MODO_CHAVE = 0;

    digitalWrite(EMBREAGEM, LOW);
    ASSINATURA_HOT_RESET = 0x0000;
    ESTADO_CTO_NOINIT    = LOW;
    DETECT_PARTIDA       = 0;
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;

    SIN_TRAVA = 0;
    digitalWrite(CONTATO1, LOW);

    TEMPO_ARRANQUE = 0;
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;
    ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 0;
    PAUSA_PARTIDA = 0;

    TEMPO_MODO_CHAVE = 0;
  }
}

void RESPOSTS_SIN_TRAVA_DESTRAVA() {
  if (digitalRead(SENS_DESTRAVA) == HIGH || digitalRead(SENS_TRAVA) == HIGH || ERRO_CRITICO_LED == true) {
    digitalWrite(SINAL_RESPOSTA, HIGH);
  } else {
    digitalWrite(SINAL_RESPOSTA, LOW);
  }
}

void TRAVA_IN_MARCHA() {
  uint8_t MARCHA_DETECTADA = digitalRead(SENS_NEUTRO);

  if (MARCHA_DETECTADA == HIGH && ESTADO_CONTATO == LOW && SIN_DESTRAVA == 1 && MARCHA_DETECT == 1 && ATIVA_BIPE == 0) {
    CHAMA_BIPE(3, 100);

    digitalWrite(EMBREAGEM, LOW);
    ASSINATURA_HOT_RESET = 0x0000;
    ESTADO_CTO_NOINIT    = LOW;
    DETECT_PARTIDA       = 0;
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    digitalWrite(CONTATO1, LOW);
    digitalWrite(ARRANQUE, LOW);

    SIN_DESTRAVA = 0;
    XDT = 0;
    TEMPO_SIN_DESTAVA = 0;
    MARCHA_DETECT = 0;

    BLOQUEIO_ARRANQUE = 1;
    ATIVA_ARRANQUE = 0;
    ESTADO_ARRANQUE = LOW;
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;
    TRAVA_PARTIDA1 = 1;

    LIGAR_ESPERA_PARTIDA = 0;
    PAUSA_PARTIDA = 0;
    ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 0;
    TEMPO_ARRANQUE = 0;
  }
}

void BOT_EXTRA_PROG() {
  static unsigned long T_CICLO_PROG = 0;
  if (millis() - T_CICLO_PROG < 50) return;
  T_CICLO_PROG = millis();

  static uint8_t ESTADO_PROG = 0;
  static unsigned long T_JANELA_PROG = 0;
  static uint8_t ULTIMO_TR_PROG = LOW;
  static uint8_t ULTIMO_DT_PROG = LOW;
  static uint8_t ULTIMA_SETA_PROG = HIGH;
  static bool SETA_DETECTADA_PROG = false;

  uint8_t TR_ATUAL   = digitalRead(SENS_TRAVA);
  uint8_t DT_ATUAL   = digitalRead(SENS_DESTRAVA);
  uint8_t SETA_ATUAL = digitalRead(SENS_SETA);

  if (ESTADO_PROG != 0) {
    if (SETA_ATUAL == LOW && ULTIMA_SETA_PROG == HIGH) {
      SETA_DETECTADA_PROG = true;
    }
  }
  ULTIMA_SETA_PROG = SETA_ATUAL;

  if (ESTADO_CONTATO == HIGH || ATIVA_ARRANQUE == 1 || SIN_TRAVA > 0 || SIN_DESTRAVA > 0) {
    ESTADO_PROG = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    LIGAR_DESLIGAR_BIPE = 0;
    SETA_DETECTADA_PROG = false;
    ULTIMO_TR_PROG = TR_ATUAL;
    ULTIMO_DT_PROG = DT_ATUAL;
    return;
  }

  switch (ESTADO_PROG) {
    case 0:
      SETA_DETECTADA_PROG = false;

      if (DT_ATUAL == HIGH && ULTIMO_DT_PROG == LOW) {
        ESTADO_PROG = 1;
        T_JANELA_PROG = millis();
      }
      else if (TR_ATUAL == HIGH && ULTIMO_TR_PROG == LOW && LIBERA_LIGAR_DESLIGAR_BIPE == 1) {
        ESTADO_PROG = 2;
        T_JANELA_PROG = millis();
      }
      break;

    case 1:
      if (millis() - T_JANELA_PROG >= 400) {
        if (!SETA_DETECTADA_PROG && SIN_DESTRAVA == 0) {
          LIBERA_LIGAR_DESLIGAR_BIPE = 1;
          LIGAR_DESLIGAR_BIPE = 0;
          XTB1 = 1;
          TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = millis();
        }
        ESTADO_PROG = 0;
      }
      break;

    case 2:
      if (millis() - T_JANELA_PROG >= 400) {
        if (!SETA_DETECTADA_PROG && SIN_TRAVA == 0) {
          LIGAR_DESLIGAR_BIPE++;
          if (LIGAR_DESLIGAR_BIPE > 3) {
            LIGAR_DESLIGAR_BIPE = 0;
          }
          XTB = 1;
          TEMPO_ZERA_ATIVA_DES_BIPE = millis();
          ZERA_ATIVA_DES_BIPE = 0;
        }
        ESTADO_PROG = 0;
      }
      break;
  }

  ULTIMO_TR_PROG = TR_ATUAL;
  ULTIMO_DT_PROG = DT_ATUAL;
}

void CHAMA_BIPE(uint8_t QTD, uint16_t VEL) {
  ATIVA_BIPE = 0;
  LIGA_DESL_BUZINA = 0;
  NUM_BIPE = QTD;
  VELOCIDADE_BIPE = VEL;
  TEMPO_FREQ_BIPE = millis();
  ATIVA_BIPE = 1;
}

void SUPERVISOR_WDT() {
  static unsigned long T_SUP_SINAL_RESPOSTA = 0;
  static unsigned long T_SUP_BIPE_BUZINA    = 0;
  static unsigned long T_SUP_ARRANQUE       = 0;

  uint8_t OK_SINAL_RESPOSTA = 0;
  uint8_t OK_BIPE_BUZINA    = 0;
  uint8_t OK_ARRANQUE       = 0;

  uint8_t CHAVE_WDT_1 = 0;
  uint8_t CHAVE_WDT_2 = 0;

  if (digitalRead(ARRANQUE) == HIGH && digitalRead(SENS_NEUTRO) == HIGH) {
    digitalWrite(ARRANQUE, LOW);
    digitalWrite(EMBREAGEM, LOW);
    ERRO_CRITICO_LED = true;
  }

  // Proteção rígida em qualquer estado contra acionamento simultâneo de Trava e Destrava
  if (digitalRead(SENS_TRAVA) == HIGH && digitalRead(SENS_DESTRAVA) == HIGH) {
    ERRO_CRITICO_LED = true;
  }

  if ((ESTADO_CONTATO == LOW && digitalRead(CONTATO) == HIGH) ||
      (ESTADO_ARRANQUE == LOW && digitalRead(ARRANQUE) == HIGH)) {
    digitalWrite(ARRANQUE, LOW);
    ERRO_CRITICO_LED = true;
  }

  if (ERRO_CRITICO_LED) {
    digitalWrite(SINAL_RESPOSTA, HIGH);
  }

  if (digitalRead(SINAL_RESPOSTA) == HIGH) {
    if (T_SUP_SINAL_RESPOSTA == 0) T_SUP_SINAL_RESPOSTA = millis();
    if (millis() - T_SUP_SINAL_RESPOSTA <= 400) OK_SINAL_RESPOSTA = 1;
  } else {
    T_SUP_SINAL_RESPOSTA = 0;
    OK_SINAL_RESPOSTA = 1;
  }

  // Margem compatível com VELOCIDADE_BIPE (ex.: 100 ms) + jitter de varredura
  uint32_t limite_bipe_ms = (uint32_t)VELOCIDADE_BIPE * 3UL + 150UL;
  if (digitalRead(BIPE_BUZINA) == HIGH) {
    if (T_SUP_BIPE_BUZINA == 0) T_SUP_BIPE_BUZINA = millis();
    if (millis() - T_SUP_BIPE_BUZINA <= limite_bipe_ms) OK_BIPE_BUZINA = 1;
  } else {
    T_SUP_BIPE_BUZINA = 0;
    OK_BIPE_BUZINA = 1;
  }

  if (digitalRead(ARRANQUE) == HIGH) {
    if (T_SUP_ARRANQUE == 0) T_SUP_ARRANQUE = millis();
    if (millis() - T_SUP_ARRANQUE <= 11000) OK_ARRANQUE = 1;
  } else {
    T_SUP_ARRANQUE = 0;
    OK_ARRANQUE = 1;
  }

  if (OK_SINAL_RESPOSTA == 1 && OK_BIPE_BUZINA == 1 && OK_ARRANQUE == 1 && !ERRO_CRITICO_LED) {
    CHAVE_WDT_1 = 0x55;
  }
  if (CHAVE_WDT_1 == 0x55) {
    CHAVE_WDT_2 = 0xAA;
  }
  if (CHAVE_WDT_1 == 0x55 && CHAVE_WDT_2 == 0xAA) {
    wdt_reset();
  }
}

void DESLIGA_POR_INOPERANCIA() {
  if (ESTADO_ARRANQUE == HIGH) {
    DETECT_PARTIDA = 1;
  }

  if (DETECT_PARTIDA == 0 && ESTADO_CONTATO == HIGH && millis() - TEMPO_ESPERA_SEM_PARTIDA > 90000UL) {
    TEMPO_ESPERA_SEM_PARTIDA = millis();
    BLOQUEIO_ARRANQUE = 1;
    BLOQUEIA_TRAVA_SETA = false;

    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;
    TRAVA_PARTIDA1 = 1;
    ATIVA_ARRANQUE = 0;
    ESTADO_ARRANQUE = LOW;
    TEMPO_ARRANQUE = 0;
    ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 0;
    PAUSA_PARTIDA = 0;
    SIN_TRAVA = 0;
    SIN_DESTRAVA = 0;
    XDT = 0;
    TEMPO_SIN_DESTAVA = 0;
    AUX_DESLIGAR = 0;
    DETECT_PARTIDA = 0;

    ATIVA_BIPE = 0;
    QUANT_BIPAR = 0;
    LIGA_DESL_BUZINA = 0;
    digitalWrite(BIPE_BUZINA, LOW);

    digitalWrite(EMBREAGEM, LOW);
    ASSINATURA_HOT_RESET = 0x0000;
    ESTADO_CTO_NOINIT    = LOW;
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    digitalWrite(CONTATO1, LOW);
    digitalWrite(ARRANQUE, LOW);
    LIGAR_DESLIGAR_BIPE = 0;
    ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 0;
  }
}

/*
void teste_reset() {
  static unsigned long tempo_inicio = 0;

  if (tempo_inicio == 0) {
    tempo_inicio = millis(); // Marca o momento em que a central ligou (ou reiniciou)
  }

  // Após 20 segundos, trava o LED A5 em HIGH via barramento de falha e o WDT reseta a placa
  if (millis() - tempo_inicio >= 20000UL) {
    ERRO_CRITICO_LED = true;
  }
}
*/
