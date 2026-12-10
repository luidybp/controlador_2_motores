#ifndef LOG_PID_H
#define LOG_PID_H

// ============================================================================
// TELEMETRIA / LOG DO CONTROLADOR PID (VALIDAÇÃO EXPERIMENTAL NO MATLAB)
// Para desativar 100% o logger na versão final do TCC (0 bytes de RAM/Flash e
// 0 ciclos de CPU), basta comentar a linha abaixo e recompilar o projeto:
// ============================================================================
#define HABILITAR_LOG_PID

#ifdef HABILITAR_LOG_PID

#include <stdint.h>

/**
  * @brief  Quantidade máxima de amostras armazenadas por ensaio do PID.
  * @note   Com a malha PI operando a 5 Hz (200 ms por amostra), 150 amostras
  *         correspondem a 30 segundos contínuos de aquisição. Altere este valor
  *         conforme a duração desejada do ensaio (o buffer CSV ajusta-se automaticamente).
  */
#define MAX_AMOSTRAS_LOG      150U

/**
  * @brief  Período entre amostras do controlador PI em milissegundos (40 ciclos x 5 ms).
  */
#define PERIODO_LOG_PID_MS    200U

/**
  * @brief  Tamanho máximo reservado por linha no CSV ("29800,800.00,1000.00,800.00,-1000.00\n").
  */
#define BYTES_POR_LINHA_CSV   44U

/**
  * @brief  Tamanho total em bytes do buffer CSV global (cabeçalho + todas as amostras).
  */
#define TAMANHO_BUFFER_CSV    (64U + (MAX_AMOSTRAS_LOG * BYTES_POR_LINHA_CSV))

/**
  * @brief  Estrutura de uma amostra de telemetria do controlador PID (Motor 1).
  * @note   Todos os campos utilizam float com sinal para preservar a resolução
  *         decimal do filtro IIR e do controlador PI, além de suportar erros
  *         negativos em situações de sobressinal (overshoot).
  */
typedef struct {
  float setpoint;         // Referência de velocidade do Motor 1 (0.0 a 800.0)
  float velocidade_atual; // Velocidade estimada via Back-EMF normalizada (emf_motor1)
  float saida_pid;        // Esforço de controle calculado pelo PID (0.0 a 800.0)
  float erro;             // Erro com sinal: setpoint - velocidade_atual
} AmostraLogPID_t;

// Variáveis globais expostas para Live Watch, GDB e STM32CubeProgrammer
extern volatile uint8_t novo_dado_pid;
extern volatile uint8_t gravacao_ativa;
extern volatile uint8_t log_pronto_exportar;
extern volatile uint16_t indice_log;
extern volatile uint32_t tamanho_relatorio_csv;
extern AmostraLogPID_t vetor_log_pid[MAX_AMOSTRAS_LOG];
extern char relatorio_pid_csv[TAMANHO_BUFFER_CSV];

// Assinaturas das funções do módulo de telemetria PID
void log_pid_publicar_amostra(float setpoint, float velocidade_atual, float saida_pid);
void log_pid_descartar_pendente(void);
void rotina_log_pid(void);

#else

// Quando HABILITAR_LOG_PID estiver comentada, todas as chamadas viram no-op
// (0 bytes de RAM/Flash e 0 ciclos de CPU, sem poluir freertos.c com #ifdef)
#define log_pid_publicar_amostra(setpoint, velocidade_atual, saida_pid) ((void)0)
#define log_pid_descartar_pendente()                                    ((void)0)
#define rotina_log_pid()                                                ((void)0)

#endif /* HABILITAR_LOG_PID */

#endif /* LOG_PID_H */
