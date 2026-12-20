#include <avr/wdt.h>
#include <stdint.h>

/* Guarda o status do reset para análise posterior, se necessário */
uint8_t mcusr_mirror __attribute__ ((section (".noinit")));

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

//  "ATUALIZAÇÃO" 18/12/2026 - VERSÃO 1.5
// RESOLVER BUGS, JANELAS DE TEMPO EM MILLIS() PURO E CARÊNCIA DE 1000ms PÓS-IGNIÇÃO
//********************************************************************************
// MÓDULO JÁ EM FUNCIONAMENTO COM WDT ON ATIVADO POR FUSE. BLINDAGEM ANTITRAVAMENTOS
// ESCRITO 0 NO BIT 4 DO HFUSE (0xC7), ATIVANDO WDT ON.
// COM ESSE RECURSO ATIVADO, SE HOUVER ALGUM TRAVAMENTO DO SISTEMA,
// WDT RESTAURA TUDO E DEVOLVE A ESTABILIDADE DO SISTEMA
// FUSE BOD ATIVADO EM 2.7V (efuse = 0xFD) | CLOCK INTERNO 2 MHz (lfuse = 0xE2 + MiniCore)

/***************************************************************
 * PROJETO: Partida Remota Integrada – Hyundai HB20
 *
 * AUTOR:
 * Antonio Valmir da Silva Moraes
 *
 * INÍCIO DE OPERAÇÃO:
 * 18/12/2025
 *
 * HISTÓRICO DO PROJETO:
 * Este projeto nasceu da necessidade de implementar uma
 * partida remota funcional utilizando o telecomando original
 * do veículo, sem módulos comerciais prontos.
 *
 * No início, a proposta era simples, porém durante o
 * desenvolvimento surgiram desafios importantes relacionados
 * ao BCM, bloqueios do telecomando, lógica de ignição,
 * segurança do neutro e controle correto do arranque.
 *
 * Após diversos testes em bancada e no veículo real,
 * a lógica foi sendo refinada até atingir um comportamento
 * estável, previsível e seguro no uso diário.
 *
 * PROPOSTA DO SISTEMA:
 * - Permitir partida remota utilizando o telecomando original
 * - Garantir segurança elétrica e lógica do veículo
 * - Respeitar estados de neutro, embreagem e ignição
 * - Evitar consumo excessivo da bateria
 * - Não interferir no funcionamento original do carro
 * - Permitir feedback sonoro (bipe) configurável pelo usuário
 * - Manter lógica simples, robusta e confiável
 *
 * OBSERVAÇÃO IMPORTANTE:
 * Este projeto encontra-se FINALIZADO e VALIDADO EM USO REAL.
 * Alterações só devem ser feitas caso seja identificado
 * algum comportamento fora da lógica prevista.
 *Correção do atropelo da partida logo no comando de ligar o contato
 *Inplementação da Função Fail Safe wdt
 *Implementação da funçaõ autodesliga por inoperância
 *18/12/2026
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
uint8_t DETECT_PARTIDA = 0;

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

// Bloqueio de carência de 1000 ms (1s) após ligar a ignição
bool BLOQUEIA_TRAVA_SETA = false;
unsigned long TEMPO_BLOQUEIO_CONTATO = 0;

void setup() {
  //clock_prescale_set(clock_div_4); // Desnecessário com lfuse = 0xE2 + MiniCore Internal 2 MHz
  MCUSR = 0;      // limpa flags de reset
  wdt_disable();

  AT_LIGAR_DESLIGAR_BIPE = EEPROM.read(5);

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

  digitalWrite(CONTATO, LOW);
  digitalWrite(CONTATO1, LOW);
  digitalWrite(EMBREAGEM, LOW);
  digitalWrite(ARRANQUE, LOW);
  digitalWrite(BIPE_BUZINA, LOW);
 
  wdt_enable(WDTO_1S);
}

void loop() {
  SUPERVISOR_WDT();           // fail safe
  DESLIGA_POR_INOPERANCIA();  // DESLIGAR O CARRO EM DETERMINADO TEMPO CASO NÃO LIGUE O MOTOR
  
  if (ESTADO_CONTATO == LOW) {
    digitalWrite(CONTATO1, LOW);
  }

  JANELAS_TEMPORAIS();
  BIPE();
  EVENTOS_LIGAR_DESLIGAR_IGNICAO();
  PARITIDA();
  ALTERNAR_MODO_CHAVE();
  RESPOSTS_SIN_TRAVA_DESTRAVA();
  BOT_EXTRA_PROG();
  TRAVA_IN_MARCHA();

  if (millis() - DEBOUNCE_SENSOR >= 50) {
    DEBOUNCE_SENSOR = millis();
    SENSORES();
    SENSOR_SETA();
  }
}

void PARITIDA() {
  static unsigned long T_TEMPO_ARRANQUE = 0;
  if (LIBERA_PARTIDA == 1 && TRAVA_PARTIDA == 0 && PAUSA_PARTIDA == 1 && ESTADO_CONTATO == HIGH && digitalRead(SENS_DESTRAVA) == LOW) {
    if (SIN_TRAVA == 1) {
      T_TEMPO_ARRANQUE = 0; 
      ATIVA_ARRANQUE = 1;
      TRAVA_PARTIDA1 = 0;
      BLOQUEIO_ARRANQUE = 0;
    }
  }

  if (digitalRead(SENS_DESTRAVA) == HIGH && ESTADO_CONTATO == HIGH) {
    REST_LIGAR_ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 1;
    PAUSA_PARTIDA = 1;
  }

  if (TRAVA_PARTIDA1 == 0 && BLOQUEIO_ARRANQUE == 0) {
    if (ATIVA_ARRANQUE == 1 && TRAVA_PARTIDA == 0 && T_TEMPO_ARRANQUE == 0) {
      T_TEMPO_ARRANQUE = millis();
      if (ESTADO_CONTATO == HIGH) {
        digitalWrite(CONTATO1, LOW);
      }
    }

    if (ATIVA_ARRANQUE == 1 && TRAVA_PARTIDA == 0 && ESTADO_ARRANQUE == LOW && millis() - T_TEMPO_ARRANQUE >= 100) {
      digitalWrite(ARRANQUE, HIGH);
      ESTADO_ARRANQUE = HIGH; 
      digitalWrite(EMBREAGEM, HIGH);
    }

    if (ATIVA_ARRANQUE == 1 && ESTADO_ARRANQUE == HIGH && millis() - T_TEMPO_ARRANQUE >= 10000) {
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
      SIN_DESTRAVA = 0;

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
  //===========================>SENSOR DESTRAVA PARA LIGAR<=====================================
  EST_SENS_DESTRAVA = digitalRead(SENS_DESTRAVA);
  if (EST_SENS_DESTRAVA == HIGH && ESTANT_SENS_DESTRAVA == LOW && ESTADO_CONTATO == LOW && LIBERA_IGNICAO == 1) {
    FLAG_DESTRAVA_SETA = 1;
    TEMPO_TIMER_DESTRAVA_SETA = millis();
    TIMER_DESTRAVA_SETA = 0;
   
    ESTANT_SENS_SETA1 = digitalRead(SENS_SETA);
    if (ESTANT_SENS_SETA1 == LOW) {
      SETA_PENDENTE_DESTRAVA = 1;
    }
  }
  ESTANT_SENS_DESTRAVA = EST_SENS_DESTRAVA;

  if (SIN_DESTRAVA > 2) {
    SIN_DESTRAVA = 0;
  }

  //========================>SENSOR DESTRAVA PARA DESLIGAR<====================================
  EST_SENS_DESTRAVA1 = digitalRead(SENS_DESTRAVA);
  if (EST_SENS_DESTRAVA1 == HIGH && ESTANT_SENS_DESTRAVA1 == LOW && ESTADO_CONTATO == HIGH) {
    TIMER_DESTRAVA_SETA1 = 0;
    FLAG_DESTRAVA_SETA1 = 1;
    TEMPO_TIMER_DESTRAVA_SETA1 = millis();

    ESTANT_SENS_SETA2 = digitalRead(SENS_SETA);
    if (ESTANT_SENS_SETA2 == LOW) {
      SETA_PENDENTE_DESTRAVA1 = 1;
    }
  } 
  ESTANT_SENS_DESTRAVA1 = EST_SENS_DESTRAVA1;

  //==============>SENSOR TRAVA<=================================================================
  EST_SENS_TRAVA = digitalRead(SENS_TRAVA);

  // Libera o bloqueio após 1000 ms (1s) com o contato ligado (ou imediatamente se o contato desligar)
  if (ESTADO_CONTATO == LOW) {
    BLOQUEIA_TRAVA_SETA = false;
  }
  if (BLOQUEIA_TRAVA_SETA == true && millis() - TEMPO_BLOQUEIO_CONTATO >= 1000) {
    BLOQUEIA_TRAVA_SETA = false;
  }

  if (digitalRead(SENS_DESTRAVA) == LOW && BLOQUEIA_TRAVA_SETA == false) {
    if (EST_SENS_TRAVA == HIGH && ESTANT_SENS_TRAVA == LOW && SIN_SETA == 0) {
      FLAG_TRAVA_SETA = 1;
      TIMER_TRAVA_SETA = 0;
      ESTANT_SENS_SETA = digitalRead(SENS_SETA);

      if (ESTANT_SENS_SETA == LOW) {
        SETA_PENDENTE_TRAVA = 1;
      }
    }
  }
  ESTANT_SENS_TRAVA = EST_SENS_TRAVA; // Atualiza a borda para evitar falso disparo por nível preso

  if (SIN_TRAVA > 1) {
    SIN_TRAVA = 0;
  }

  if (digitalRead(SENS_CONTATO) == LOW && ESTADO_CONTATO == HIGH) {
    TRAVA_PARTIDA = 0;
    ATIVA_MODO_CHAVE = 0;
  }

  EST_SENS_CONTATO = digitalRead(SENS_CONTATO);
  if (EST_SENS_CONTATO == HIGH && ESTANT_CONTATO == LOW) {
    TRAVA_PARTIDA = 1;
    if (ESTADO_CONTATO == HIGH) { 
      ATIVA_MODO_CHAVE = 1;
      AUXIAR_MODO_CHAVE = 1;
      TEMPO_MODO_CHAVE = millis();
      MODO_CHAVE = 0;
    }
  }
  ESTANT_CONTATO = EST_SENS_CONTATO;
}

void SENSOR_SETA() {
  EST_SENS_SETA = digitalRead(SENS_SETA);

  if (FLAG_TRAVA_SETA == 1 && ((EST_SENS_SETA == LOW && ESTANT_SENS_SETA == HIGH) || (SETA_PENDENTE_TRAVA == 1))) {
    SETA_PENDENTE_TRAVA = 0;
    FLAG_TRAVA_SETA = 0;

    XTR = 1;
    TEMPO_SIN_TAVA = millis();   
    SIN_TRAVA++;

    ZERA_SIN_TRAVA = 0;
    ZERA_SIN_DESTRAVA = 0;
    SIN_DESTRAVA = 0;

    if (ESTADO_CONTATO == LOW) {
      LIBERA_IGNICAO = 1;
      XLI = 1;
      TEMPO_ZERA_LIBERA_IGNICAO = millis();
    }

    if (ESTADO_CONTATO == HIGH) {
      LIBERA_PARTIDA = 1;
    }
  }
  ESTANT_SENS_SETA = EST_SENS_SETA;

  EST_SENS_SETA1 = digitalRead(SENS_SETA);
  if (FLAG_DESTRAVA_SETA == 1 && ((EST_SENS_SETA == LOW && ESTANT_SENS_SETA == HIGH) || (SETA_PENDENTE_DESTRAVA == 1))) {
    MARCHA_DETECT = 1;
    SETA_PENDENTE_DESTRAVA = 0;
    FLAG_DESTRAVA_SETA = 0;

    XDT = 1;
    SIN_DESTRAVA++;
    ZERA_SIN_DESTRAVA = 0;
    MODO_CHAVE = 0;
    ATIVA_MODO_CHAVE = 0;
    TRAVA_PARTIDA1 = 1;
    ATIVA_SINAL_RESPOSTA = 1;
    LIGAR_ESPERA_PARTIDA = 1;
    TEMPO_ESPERA_PARTIDA = millis();
    PAUSA_PARTIDA = 1;
    AUX_DESLIGAR = 0;
    ESPERA_PARTIDA = 0;
  }
  ESTANT_SENS_SETA1 = EST_SENS_SETA1;

  EST_SENS_SETA2 = digitalRead(SENS_SETA);
  if (FLAG_DESTRAVA_SETA1 == 1 && ((EST_SENS_SETA2 == LOW && ESTANT_SENS_SETA2 == HIGH) || (SETA_PENDENTE_DESTRAVA1 == 1))) {
    SETA_PENDENTE_DESTRAVA1 = 0;
    FLAG_DESTRAVA_SETA1 = 0;
    
    XDT = 1;
    SIN_DESTRAVA++;
    ZERA_SIN_DESTRAVA = 0;
    MODO_CHAVE = 0;
    ATIVA_MODO_CHAVE = 0;
    AUX_DESLIGAR = 1;
  }
  ESTANT_SENS_SETA2 = EST_SENS_SETA2;
}

void JANELAS_TEMPORAIS() {
  if (XDT == 1 && TEMPO_SIN_DESTAVA == 0) {
    TEMPO_SIN_DESTAVA = millis();
  }
  if (XDT == 1 && millis() - TEMPO_SIN_DESTAVA >= 6000) {
    ZERA_SIN_DESTRAVA = 0;
    ZERA_SIN_TRAVA = 0;
    XDT = 0;
    SIN_DESTRAVA = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    NUM_BIPE = 0;
    TEMPO_SIN_DESTAVA = 0;
  }

  if (XTR == 1 && TEMPO_SIN_TAVA == 0) {
    TEMPO_SIN_TAVA = millis();
  }
  if (XTR == 1 && millis() - TEMPO_SIN_TAVA > 1500) {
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

  if (FLAG_TRAVA_SETA == 1 && TEMPO_TIMER_TRAVA_SETA == 0) {
    TEMPO_TIMER_TRAVA_SETA = millis();
  }
  if (FLAG_TRAVA_SETA == 1 && millis() - TEMPO_TIMER_TRAVA_SETA >= 550) {
    FLAG_TRAVA_SETA = 0;
    SIN_SETA = 0;
    SETA_PENDENTE_TRAVA = 0;
    TEMPO_TIMER_TRAVA_SETA = 0;
  }
  if (FLAG_TRAVA_SETA == 0) {
    SETA_PENDENTE_TRAVA = 0;
  }

  if (FLAG_DESTRAVA_SETA == 1 && TEMPO_TIMER_DESTRAVA_SETA == 0) {
    TEMPO_TIMER_DESTRAVA_SETA = millis();
  }
  if (FLAG_DESTRAVA_SETA == 1 && millis() - TEMPO_TIMER_DESTRAVA_SETA >= 550) {
    FLAG_DESTRAVA_SETA = 0;
    TIMER_DESTRAVA_SETA = 0;
    TEMPO_TIMER_DESTRAVA_SETA = 0;
  }
  if (FLAG_DESTRAVA_SETA == 0) {
    SETA_PENDENTE_DESTRAVA = 0;
  }

  if (FLAG_DESTRAVA_SETA1 == 1 && TEMPO_TIMER_DESTRAVA_SETA1 == 0) {
    TEMPO_TIMER_DESTRAVA_SETA1 = millis();
  }
  if (FLAG_DESTRAVA_SETA1 == 1 && millis() - TEMPO_TIMER_DESTRAVA_SETA1 >= 550) {
    FLAG_DESTRAVA_SETA1 = 0;
    TIMER_DESTRAVA_SETA1 = 0;
    TEMPO_TIMER_DESTRAVA_SETA1 = 0;
  }
  if (FLAG_DESTRAVA_SETA1 == 0) {
    SETA_PENDENTE_DESTRAVA1 = 0;
  }

  if (XLI == 1 && TEMPO_ZERA_LIBERA_IGNICAO == 0) {
    TEMPO_ZERA_LIBERA_IGNICAO = millis();
  }
  if (XLI == 1 && millis() - TEMPO_ZERA_LIBERA_IGNICAO >= 10000) { 
    LIBERA_IGNICAO = 0;
    XLI = 0;
    TEMPO_ZERA_LIBERA_IGNICAO = 0;
  }

  if (ESTADO_CONTATO == HIGH && LIGAR_ESPERA_PARTIDA == 1 && TEMPO_ESPERA_PARTIDA == 0) {
    TEMPO_ESPERA_PARTIDA = millis();
  }
  if (ESTADO_CONTATO == HIGH && LIGAR_ESPERA_PARTIDA == 1 && millis() - TEMPO_ESPERA_PARTIDA >= 13000) {
    ESPERA_PARTIDA = 0;
    LIGAR_ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 1;
    PAUSA_PARTIDA = 0;
    TEMPO_ESPERA_PARTIDA = 0;
  }
  if (REST_LIGAR_ESPERA_PARTIDA == 0) {
    LIGAR_ESPERA_PARTIDA = 1;
  }
}

void EVENTOS_LIGAR_DESLIGAR_IGNICAO() {
  //====>EVENTO DE LIGAR O CONTATO<=============================================================
  if (SIN_DESTRAVA == 2 && ESTADO_CONTATO == LOW && LIBERA_IGNICAO == 1) {
    BLOQUEIA_TRAVA_SETA = true;           // Bloqueia trava+seta por 1000 ms (1s) pós-ignição
    TEMPO_BLOQUEIO_CONTATO = millis();    // Inicia contagem dos 1000 ms
    BLOQUEIO_ARRANQUE = 1;
    DETECT_PARTIDA = 0;
    TEMPO_ESPERA_SEM_PARTIDA = millis();

    digitalWrite(EMBREAGEM, LOW);
    digitalWrite(CONTATO, HIGH);
    ESTADO_CONTATO = HIGH;
    digitalWrite(CONTATO1, HIGH);
    SIN_TRAVA = 0;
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
    PAUSA_PARTIDA = 1;                    // Garante partida armada mesmo após soltar o destrava
  }

  //====>EVENTO DE DESLIGAR O CONTATO<==========================================================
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
    DETECT_PARTIDA = 0;

    ATIVA_BIPE = 0;
    QUANT_BIPAR = 0;
    LIGA_DESL_BUZINA = 0;
    digitalWrite(BIPE_BUZINA, LOW);

    digitalWrite(EMBREAGEM, LOW);
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    LIBERA_PARTIDA = 0;
    SIN_TRAVA = 0;
    digitalWrite(CONTATO1, LOW);
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;  
    TEMPO_ARRANQUE = 0;
    digitalWrite(ARRANQUE, LOW);
    LIGAR_DESLIGAR_BIPE = 0;
    ATIVA_BIPE = 0;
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
  static unsigned long T_TEMPO_SINAL_RESPOSTA = 0;

  if ((digitalRead(SENS_DESTRAVA) == HIGH || digitalRead(SENS_TRAVA) == HIGH) && ATIVA_SINAL_RESPOSTA == 0) {
    ATIVA_SINAL_RESPOSTA = 1;
    T_TEMPO_SINAL_RESPOSTA = millis();
  }

  if (ATIVA_SINAL_RESPOSTA == 1 && millis() - T_TEMPO_SINAL_RESPOSTA >= 100) {
    ATIVA_SINAL_RESPOSTA = 0;
    digitalWrite(SINAL_RESPOSTA, LOW);
    T_TEMPO_SINAL_RESPOSTA = 0;
  }

  if (ATIVA_SINAL_RESPOSTA == 1) {
    digitalWrite(SINAL_RESPOSTA, HIGH);
  }
}

void TRAVA_IN_MARCHA() {
  uint8_t MARCHA_DETECTADA = digitalRead(SENS_NEUTRO);

  if (MARCHA_DETECTADA == HIGH && ESTADO_CONTATO == LOW && SIN_DESTRAVA == 1 && MARCHA_DETECT == 1 && ATIVA_BIPE == 0) {
    CHAMA_BIPE(3, 100);

    digitalWrite(EMBREAGEM, LOW);
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    digitalWrite(CONTATO1, LOW);
    digitalWrite(ARRANQUE, LOW);

    SIN_DESTRAVA = 0;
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
/*
void BOT_EXTRA_PROG() {    
  static unsigned long TEMPO_LIGAR_DESLIGAR_BIPE = 0;
  EST_SENS_TRAVA1 = digitalRead(SENS_TRAVA);
  EST_SENS_DESTRAVA2 = digitalRead(SENS_DESTRAVA);
  EST_SENS_SETA3 = digitalRead(SENS_SETA);
  EST_SENS_SETA4 = digitalRead(SENS_SETA);

  if (EST_SENS_TRAVA1 == LOW && ESTANT_SENS_TRAVA1 == HIGH && ESTADO_CONTATO == LOW && EST_SENS_CONTATO == LOW) {
    if (LIBERA_LIGAR_DESLIGAR_BIPE == 1) {
      XTB = 1;
      XTS_TR = 1;
      BOT_IN_TR = 0;
      FLAG_SENS_SETA_TR_ATRASO = 1;
      TEMPO_ZERA_G_SEN_TR = millis(); 
      TEMPO_ZERA_ATIVA_DES_BIPE = millis();
      ZERA_ATIVA_DES_BIPE = 0;
    }
  }
  ESTANT_SENS_TRAVA1 = EST_SENS_TRAVA1;

  if (XTS_TR == 1 && millis() - TEMPO_ZERA_G_SEN_TR > 700) {
    XTS_TR = 0;
    AUX_BOT_IN_TR = 1; 
  }

  if (BOT_IN_TR == 0 && AUX_BOT_IN_TR == 1) {
    if (millis() - TEMPO_LIGAR_DESLIGAR_BIPE >= 180) {
      TEMPO_LIGAR_DESLIGAR_BIPE = millis();
      LIGAR_DESLIGAR_BIPE++;

      if (LIGAR_DESLIGAR_BIPE > 3) {
        LIGAR_DESLIGAR_BIPE = 0;
      }
      AUX_BOT_IN_TR = 0;
    }
  }

  if (FLAG_SENS_SETA_TR_ATRASO == 1 && EST_SENS_SETA4 == LOW && ESTANT_SENS_SETA4 == HIGH) {
    BOT_IN_TR = 1;
  }
  ESTANT_SENS_SETA4 = EST_SENS_SETA4;

  if (EST_SENS_DESTRAVA2 == LOW && ESTANT_SENS_DESTRAVA2 == HIGH && ESTADO_CONTATO == LOW && EST_SENS_CONTATO == LOW) {
    FLAG_SENS_SETA_TR_ATRASO = 0;
    XTS_TR = 0;
    FLAG_SENS_SETA_DT_ATRASO = 1;
    BOT_IN_DT = 0; 
    XTST = 1;
    TEMPO_ZERA_G_SEN_DT = millis();
    TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = millis();
  }

  if (XTST == 1 && millis() - TEMPO_ZERA_G_SEN_DT > 700) {
    XTST = 0;
    XTB1 = 1;
 
    if (BOT_IN_DT == 0) {
      LIBERA_LIGAR_DESLIGAR_BIPE = 1;
      TEMPO_LIGAR_DESLIGAR_BIPE = 0;
    } 
  }
  ESTANT_SENS_DESTRAVA2 = EST_SENS_DESTRAVA2;

  if (FLAG_SENS_SETA_DT_ATRASO == 1 && EST_SENS_SETA3 == LOW && ESTANT_SENS_SETA3 == HIGH) {
    BOT_IN_DT = 1;
  }
  ESTANT_SENS_SETA3 = EST_SENS_SETA3;    
}
*/

void BOT_EXTRA_PROG() {
  // Estados da máquina:
  // 0 = Ocioso
  // 1 = Pulso Destrava em andamento (monitorando seta)
  // 2 = Aguardando janela pós-Destrava (750ms sem seta)
  // 3 = Pulso Trava em andamento (monitorando seta)
  // 4 = Aguardando janela pós-Trava (750ms sem seta)
  static uint8_t ESTADO_PROG = 0;
  static unsigned long T_JANELA_PROG = 0;
  static unsigned long T_DEBOUNCE_PROG = 0;
  static uint8_t ULTIMO_TR_PROG = LOW;
  static uint8_t ULTIMO_DT_PROG = LOW;
  static uint8_t ULTIMA_SETA_PROG = HIGH;

  // 1. Trava de segurança: só funciona com ignição desligada, fora de partida
  //    e sem uso recente da chave (SIN_DESTRAVA == 0 e SIN_TRAVA == 0)
  if (ESTADO_CONTATO == HIGH || digitalRead(SENS_CONTATO) == HIGH || ATIVA_ARRANQUE == 1 || SIN_DESTRAVA > 0 || SIN_TRAVA > 0) {
    ESTADO_PROG = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    LIGAR_DESLIGAR_BIPE = 0;
    return;
  }

  // 2. Debounce de 35ms para evitar ruído elétrico
  if (millis() - T_DEBOUNCE_PROG < 35) return;
  T_DEBOUNCE_PROG = millis();

  uint8_t TR_ATUAL   = digitalRead(SENS_TRAVA);
  uint8_t DT_ATUAL   = digitalRead(SENS_DESTRAVA);
  uint8_t SETA_ATUAL = digitalRead(SENS_SETA);

  // Detecta se a seta piscou (borda de descida OU nível LOW ativo)
  bool SETA_ACIONADA = (SETA_ATUAL == LOW) || (SETA_ATUAL == LOW && ULTIMA_SETA_PROG == HIGH);
  ULTIMA_SETA_PROG = SETA_ATUAL;

  // BLINDAGEM GLOBAL: Se a seta acionar a qualquer momento durante a análise,
  // veio do telecomando da chave -> ABORTA TUDO!
  if (SETA_ACIONADA && ESTADO_PROG != 0) {
    ESTADO_PROG = 0;
    LIBERA_LIGAR_DESLIGAR_BIPE = 0;
    LIGAR_DESLIGAR_BIPE = 0;
    XTB = 0;
    XTB1 = 0;
    ULTIMO_TR_PROG = TR_ATUAL;
    ULTIMO_DT_PROG = DT_ATUAL;
    return;
  }

  switch (ESTADO_PROG) {
    case 0: // OCIOSO: Aguarda início de um pulso puro (sem seta)
      if (DT_ATUAL == HIGH && ULTIMO_DT_PROG == LOW && TR_ATUAL == LOW && !SETA_ACIONADA) {
        ESTADO_PROG = 1; // Começou pulso de DESTRAVA
        T_JANELA_PROG = millis();
      } 
      else if (TR_ATUAL == HIGH && ULTIMO_TR_PROG == LOW && DT_ATUAL == LOW && LIBERA_LIGAR_DESLIGAR_BIPE == 1 && !SETA_ACIONADA) {
        ESTADO_PROG = 3; // Começou pulso de TRAVA (já habilitado pelo destrava interno)
        T_JANELA_PROG = millis();
      }
      break;

    case 1: // PULSO DESTRAVA ATIVO
      if (DT_ATUAL == LOW) {
        // Soltou o botão de destrava sem seta até agora -> inicia janela de confirmação
        ESTADO_PROG = 2;
        T_JANELA_PROG = millis();
      } else if (millis() - T_JANELA_PROG > 1500) {
        // Pulso preso por mais de 1.5s -> aborta por segurança
        ESTADO_PROG = 0;
      }
      break;

    case 2: // JANELA PÓS-DESTRAVA (750ms garantindo que a BCM não vai piscar a seta)
      if (TR_ATUAL == HIGH || DT_ATUAL == HIGH) {
        // Outro botão apertado rápido demais antes de validar -> aborta
        ESTADO_PROG = 0;
      } else if (millis() - T_JANELA_PROG >= 750) {
        // Confirmado! Foi o botão interno de DESTRAVA
        LIBERA_LIGAR_DESLIGAR_BIPE = 1;
        LIGAR_DESLIGAR_BIPE = 0;
        XTB1 = 1;
        TEMPO_ZERA_LIBERA_LIGAR_DESLIGAR_BIPE = millis();
        ESTADO_PROG = 0;
      }
      break;

    case 3: // PULSO TRAVA ATIVO
      if (TR_ATUAL == LOW) {
        // Soltou o botão de trava sem seta até agora -> inicia janela de confirmação
        ESTADO_PROG = 4;
        T_JANELA_PROG = millis();
      } else if (millis() - T_JANELA_PROG > 1500) {
        ESTADO_PROG = 0;
      }
      break;

    case 4: // JANELA PÓS-TRAVA (750ms garantindo que a BCM não vai piscar a seta)
      if (DT_ATUAL == HIGH) {
        // Se apertar destrava no meio, aborta
        ESTADO_PROG = 0;
      } else if (millis() - T_JANELA_PROG >= 750) {
        // Confirmado! Foi um clique válido no botão interno de TRAVA
        LIGAR_DESLIGAR_BIPE++;
        XTB = 1;
        TEMPO_ZERA_ATIVA_DES_BIPE = millis();
        ZERA_ATIVA_DES_BIPE = 0;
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

  // 1. SINAL_RESPOSTA (A5): se ficar HIGH > 250 ms, para de chamar wdt_reset()
  if (digitalRead(SINAL_RESPOSTA) == HIGH) {
    if (T_SUP_SINAL_RESPOSTA == 0) T_SUP_SINAL_RESPOSTA = millis();
    if (millis() - T_SUP_SINAL_RESPOSTA <= 250) OK_SINAL_RESPOSTA = 1;
  } else {
    T_SUP_SINAL_RESPOSTA = 0;
    OK_SINAL_RESPOSTA = 1;
  }

  // 2. BIPE_BUZINA (11): se ficar HIGH > 200 ms, para de chamar wdt_reset()
  if (digitalRead(BIPE_BUZINA) == HIGH) {
    if (T_SUP_BIPE_BUZINA == 0) T_SUP_BIPE_BUZINA = millis();
    if (millis() - T_SUP_BIPE_BUZINA <= 200) OK_BIPE_BUZINA = 1;
  } else {
    T_SUP_BIPE_BUZINA = 0;
    OK_BIPE_BUZINA = 1;
  }

  // 3. ARRANQUE (12): se ficar HIGH > 11000 ms, para de chamar wdt_reset()
  if (digitalRead(ARRANQUE) == HIGH) {
    if (T_SUP_ARRANQUE == 0) T_SUP_ARRANQUE = millis();
    if (millis() - T_SUP_ARRANQUE <= 11000) OK_ARRANQUE = 1;
  } else {
    T_SUP_ARRANQUE = 0;
    OK_ARRANQUE = 1;
  }

  // Só alimenta o WDT se TODAS as portas estiverem saudáveis
  if (OK_SINAL_RESPOSTA == 1 && OK_BIPE_BUZINA == 1 && OK_ARRANQUE == 1) {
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
    DETECT_PARTIDA = 0;

    ATIVA_BIPE = 0;
    QUANT_BIPAR = 0;
    LIGA_DESL_BUZINA = 0;
    digitalWrite(BIPE_BUZINA, LOW);

    digitalWrite(EMBREAGEM, LOW);
    digitalWrite(CONTATO, LOW);
    ESTADO_CONTATO = LOW;
    LIBERA_PARTIDA = 0;
    SIN_TRAVA = 0;
    digitalWrite(CONTATO1, LOW);
    LIBERA_PARTIDA = 0;
    TRAVA_PARTIDA = 1;  
    TEMPO_ARRANQUE = 0;
    digitalWrite(ARRANQUE, LOW);
    LIGAR_DESLIGAR_BIPE = 0;
    ATIVA_BIPE = 0;
    ESPERA_PARTIDA = 0;
    REST_LIGAR_ESPERA_PARTIDA = 0;
  }
}
