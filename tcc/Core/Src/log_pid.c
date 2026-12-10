#include "log_pid.h"

#ifdef HABILITAR_LOG_PID

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

// Variáveis ponte (escritas na StartTaskControle a 5 Hz e lidas na StartTaskIHM a 50 Hz)
static volatile float ponte_setpoint_m1 = 0.0f;
static volatile float ponte_velocidade_m1 = 0.0f;
static volatile float ponte_saida_pid_m1 = 0.0f;
volatile uint8_t novo_dado_pid = 0U;

// Variáveis de controle da captura (manipuláveis via Live Watch sem resetar o MCU)
volatile uint8_t gravacao_ativa = 0U;         // Coloque em 1 no Live Watch para iniciar/reiniciar um ensaio
volatile uint8_t log_pronto_exportar = 0U;    // Sobe para 1 quando o CSV estiver pronto (ideal para Breakpoint)
volatile uint16_t indice_log = 0U;            // Quantidade de amostras já gravadas (0 a MAX_AMOSTRAS_LOG)
volatile uint32_t tamanho_relatorio_csv = 0U; // Tamanho útil em bytes do texto CSV gerado

// Vetor de amostras e buffer CSV em memória global (fora da stack das tarefas FreeRTOS)
AmostraLogPID_t vetor_log_pid[MAX_AMOSTRAS_LOG];
char relatorio_pid_csv[TAMANHO_BUFFER_CSV];

/**
  * @brief  Formata um número em ponto flutuante com 2 casas decimais em string.
  * @note   O linker do projeto usa --specs=nano.specs (newlib-nano) sem "-u _printf_float",
  *         portanto "%f" não é suportado no snprintf padrão. Esta função converte o valor
  *         com aritmética inteira com sinal, preservando corretamente valores negativos
  *         (inclusive entre -1.0 e 0.0, como -0.45) sem custo extra de Flash/stack.
  * @param  destino     Ponteiro para o buffer de saída.
  * @param  tam_destino Tamanho total do buffer de saída em bytes.
  * @param  valor       Valor float a ser formatado.
  * @retval int         Quantidade de caracteres escritos (mesmo retorno de snprintf).
  */
static int formatar_float_2dec(char *destino, size_t tam_destino, float valor)
{
  int32_t escalado;

  if (valor >= 0.0f)
  {
    escalado = (int32_t)((valor * 100.0f) + 0.5f);
  }
  else
  {
    escalado = (int32_t)((valor * 100.0f) - 0.5f);
  }

  const char *sinal = (escalado < 0) ? "-" : "";
  int32_t abs_escalado = (escalado < 0) ? -escalado : escalado;
  long parte_inteira = (long)(abs_escalado / 100);
  long parte_decimal = (long)(abs_escalado % 100);

  return snprintf(destino, tam_destino, "%s%ld.%02ld", sinal, parte_inteira, parte_decimal);
}

/**
  * @brief  Formata todas as amostras coletadas em vetor_log_pid para o buffer CSV global.
  * @note   Gera o texto pronto para importação no MATLAB via readtable() com cabeçalho
  *         "t_ms,setpoint,velocidade_atual,saida_pid,erro" e proteção rigorosa contra
  *         estouro de buffer a cada linha escrita.
  * @param  None
  * @retval None
  */
static void formatar_relatorio_csv(void)
{
  size_t pos = 0U;
  size_t espaco_restante = sizeof(relatorio_pid_csv);
  int escritos = 0;

  memset(relatorio_pid_csv, 0, sizeof(relatorio_pid_csv));
  tamanho_relatorio_csv = 0U;

  escritos = snprintf(&relatorio_pid_csv[pos], espaco_restante,
                      "t_ms,setpoint,velocidade_atual,saida_pid,erro\n");
  if ((escritos < 0) || ((size_t)escritos >= espaco_restante))
  {
    tamanho_relatorio_csv = (uint32_t)strlen(relatorio_pid_csv);
    return;
  }

  pos += (size_t)escritos;
  espaco_restante -= (size_t)escritos;

  for (uint16_t i = 0U; i < MAX_AMOSTRAS_LOG; i++)
  {
    char str_sp[20];
    char str_vel[20];
    char str_pid[20];
    char str_err[20];
    uint32_t tempo_ms = (uint32_t)i * PERIODO_LOG_PID_MS;

    (void)formatar_float_2dec(str_sp,  sizeof(str_sp),  vetor_log_pid[i].setpoint);
    (void)formatar_float_2dec(str_vel, sizeof(str_vel), vetor_log_pid[i].velocidade_atual);
    (void)formatar_float_2dec(str_pid, sizeof(str_pid), vetor_log_pid[i].saida_pid);
    (void)formatar_float_2dec(str_err, sizeof(str_err), vetor_log_pid[i].erro);

    escritos = snprintf(&relatorio_pid_csv[pos], espaco_restante,
                        "%lu,%s,%s,%s,%s\n",
                        (unsigned long)tempo_ms,
                        str_sp,
                        str_vel,
                        str_pid,
                        str_err);

    if ((escritos < 0) || ((size_t)escritos >= espaco_restante))
    {
      pos = strlen(relatorio_pid_csv);
      break;
    }

    pos += (size_t)escritos;
    espaco_restante -= (size_t)escritos;
  }

  tamanho_relatorio_csv = (uint32_t)pos;
}

/**
  * @brief  Publica uma nova amostra calculada pelo controlador PID (5 Hz) nas variáveis ponte.
  * @note   Deve ser chamada na StartTaskControle imediatamente após o cálculo do esforço do PID
  *         no ciclo_pi == 39. Aciona a flag novo_dado_pid para sincronismo com a StartTaskIHM.
  * @param  setpoint         Referência de velocidade desejada para o Motor 1.
  * @param  velocidade_atual Velocidade estimada via Back-EMF normalizada (emf_motor1).
  * @param  saida_pid        Esforço de controle calculado pelo controlador PI/PID.
  * @retval None
  */
void log_pid_publicar_amostra(float setpoint, float velocidade_atual, float saida_pid)
{
  ponte_setpoint_m1   = setpoint;
  ponte_velocidade_m1 = velocidade_atual;
  ponte_saida_pid_m1  = saida_pid;
  novo_dado_pid       = 1U;
}

/**
  * @brief  Descarta eventual amostra pendente na ponte de sincronismo.
  * @note   Chamada quando o sistema está travado (sistema_liberado != SISTEMA_LIBERADO)
  *         para evitar que dados antigos sejam gravados ao liberar os motores.
  * @param  None
  * @retval None
  */
void log_pid_descartar_pendente(void)
{
  novo_dado_pid = 0U;
}

/**
  * @brief  Rotina de aquisição sincronizada de dados do controlador PID para o MATLAB.
  * @note   Chamada periodicamente na StartTaskIHM (50 Hz / 20 ms), mas grava apenas
  *         quando gravacao_ativa == 1, sistema_liberado == SISTEMA_LIBERADO e a flag
  *         novo_dado_pid == 1 (sinalizada a 5 Hz pela StartTaskControle no ciclo_pi == 39).
  *         Ao completar MAX_AMOSTRAS_LOG amostras, formata relatorio_pid_csv, encerra
  *         gravacao_ativa = 0 e levanta log_pronto_exportar = 1.
  *         Para disparar um novo ensaio via Live Watch sem resetar o MCU, basta setar
  *         gravacao_ativa = 1 novamente: o índice e o buffer são reiniciados automaticamente.
  * @param  None
  * @retval None
  */
void rotina_log_pid(void)
{
  if ((gravacao_ativa != 1U) || (sistema_liberado != SISTEMA_LIBERADO))
  {
    return;
  }

  // Reinício automático ao rearmar gravacao_ativa = 1 via Live Watch após um ensaio anterior
  if ((log_pronto_exportar != 0U) || (indice_log >= MAX_AMOSTRAS_LOG))
  {
    indice_log = 0U;
    log_pronto_exportar = 0U;
    tamanho_relatorio_csv = 0U;
    memset(relatorio_pid_csv, 0, sizeof(relatorio_pid_csv));

    taskENTER_CRITICAL();
    novo_dado_pid = 0U;
    taskEXIT_CRITICAL();
    return;
  }

  // Leitura atômica das variáveis ponte para evitar condição de corrida com a StartTaskControle
  float sp_local = 0.0f;
  float vel_local = 0.0f;
  float pid_local = 0.0f;
  uint8_t tem_dado_novo = 0U;

  taskENTER_CRITICAL();
  if (novo_dado_pid == 1U)
  {
    sp_local      = ponte_setpoint_m1;
    vel_local     = ponte_velocidade_m1;
    pid_local     = ponte_saida_pid_m1;
    novo_dado_pid = 0U;
    tem_dado_novo = 1U;
  }
  taskEXIT_CRITICAL();

  if (tem_dado_novo == 0U)
  {
    return;
  }

  vetor_log_pid[indice_log].setpoint         = sp_local;
  vetor_log_pid[indice_log].velocidade_atual = vel_local;
  vetor_log_pid[indice_log].saida_pid        = pid_local;
  vetor_log_pid[indice_log].erro             = sp_local - vel_local;
  indice_log++;

  if (indice_log >= MAX_AMOSTRAS_LOG)
  {
    formatar_relatorio_csv();
    gravacao_ativa = 0U;
    log_pronto_exportar = 1U; // Ponto ideal para Breakpoint ou verificação no Live Watch
  }
}

#else

// Evita aviso "-Wpedantic: ISO C forbids an empty translation unit" com 0 bytes de RAM/Flash
typedef int log_pid_desativado_t;

#endif /* HABILITAR_LOG_PID */
