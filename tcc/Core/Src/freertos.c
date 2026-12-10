/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h" // Biblioteca da camada CMSIS-OS do FreeRTOS

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc.h"
#include "tim.h"
#include "pid.h"
#include "log_pid.h" // Telemetria do PID para MATLAB (comente HABILITAR_LOG_PID em log_pid.h para desativar)
//#include "lcd_i2c.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Retorna o maior valor entre a e b (usado na limitação do CCR mínimo do PWM invertido)
#define MAX(a,b) (((a)>(b))?(a):(b))

// Limiar mínimo de tensão normalizada (0 a 1000) para considerar o barramento energizado
#define LIMIAR_MIN_VBUS 15U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
const uint32_t periodo_controle_ms = 5U;  // 5 ms (200 Hz) para proteção e filtro rápido
const uint32_t periodo_ihm_ms = 20U;      // 20 ms (50 Hz) para botão e IHM
uint8_t divisor_lcd = 0;
/* USER CODE END Variables */
/* Definitions for TaskControle */
osThreadId_t TaskControleHandle;
const osThreadAttr_t TaskControle_attributes = {
  .name = "TaskControle",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for TaskIHM */
osThreadId_t TaskIHMHandle;
const osThreadAttr_t TaskIHM_attributes = {
  .name = "TaskIHM",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
// Protótipos das funções de main.c (funcao_51, verifica_botao, inicializacao, emf, zera_pwm) estão em main.h
//extern void atualiza_display(void);
/* USER CODE END FunctionPrototypes */

void StartTaskControle(void *argument);
void StartTaskIHM(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of TaskControle */
  TaskControleHandle = osThreadNew(StartTaskControle, NULL, &TaskControle_attributes);

  /* creation of TaskIHM */
  TaskIHMHandle = osThreadNew(StartTaskIHM, NULL, &TaskIHM_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartTaskControle */
/**
  * @brief  Function implementing the TaskControle thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTaskControle */
void StartTaskControle(void *argument)
{
  /* USER CODE BEGIN StartTaskControle */

  // =========================================================================
  // SINTONIA DO CONTROLADOR PI (Alterar Kp e Ki AQUI durante os testes)
  // =========================================================================
  PID_Controller pid_motor1;
  pid_motor1.Kp = 0.7364f;  // Ganho Proporcional do Motor 1 (sintonia Ziegler-Nichols)
  pid_motor1.Ki = 0.0628f;  // Ganho Integral do Motor 1 (sintonia Ziegler-Nichols)
  pid_motor1.Ts = 0.2f;     // 200 ms (5 Hz = 40 ciclos de 5 ms)
  pid_motor1.soma_integral = 0.0f;
  pid_motor1.limite_max = (float)(1000U - PWM_MAX); // Limite de hardware (800)
  pid_motor1.limite_min = 0.0f;

  PID_Controller pid_motor2;
  pid_motor2.Kp = 0.6429f;  // Z-N normalizado (T = 2.40s) | Conservador (T = 1.00s): 0.2679f
  pid_motor2.Ki = 0.0574f;  // Z-N normalizado (Ti = 11.2s) | Conservador (T = 1.00s): 0.0239f
  pid_motor2.Ts = 0.2f;     // 200 ms (5 Hz = 40 ciclos de 5 ms)
  pid_motor2.soma_integral = 0.0f;
  pid_motor2.limite_max = (float)(1000U - PWM_MAX); // Limite de hardware (800)
  pid_motor2.limite_min = 0.0f;

  // Variáveis de estado da malha de 5 Hz (40 ciclos * 5 ms = 200 ms)
  uint8_t ciclo_pi = 0;
  float saida_pid_motor1 = 0.0f;
  float saida_pid_motor2 = 0.0f;

  /* Infinite loop */
  uint32_t tick_controle = osKernelGetTickCount();
  for(;;)
  {
    // Proteção ANSI 51 vigia a corrente todos os 5 ms (200 Hz)
    funcao_51(); 
    
    if (sistema_liberado == SISTEMA_LIBERADO) { 

      // 1. Fotografa as leituras do DMA localmente para evitar Race Condition
      uint16_t adc_bruto_velocidade = buffer_adc_dma[ADC_IDX_VELOCIDADE];
      uint16_t adc_bruto_spin = buffer_adc_dma[ADC_IDX_SPIN];

      pot_velocidade = (uint32_t)MAP((int32_t)adc_bruto_velocidade, 0, ADC_ESCALA, 0, (int32_t)(1000U - PWM_MAX)); // Velocidade (0 a 800)
      pot_spin = (uint32_t)MAP((int32_t)adc_bruto_spin, 0, ADC_ESCALA, 0, 1000);                                   // Spin (0 a 1000)

      // 2. Filtro IIR passa-baixas nos potenciômetros (atualizado a 200 Hz para resposta suave)
      velocidade_filtrada = (ALPHA_IIR * (float)pot_velocidade) + ((1.0f - ALPHA_IIR) * velocidade_filtrada);
      spin_filtrado = (ALPHA_IIR * (float)pot_spin) + ((1.0f - ALPHA_IIR) * spin_filtrado); 

      // 3. Cálculo dos Setpoints com compensação de saturação do Spin
      float fator_spin = spin_filtrado / 10000.0f; // Até +10% no Motor 1
      float setpoint_motor1 = velocidade_filtrada * (1.0f + fator_spin); 
      float setpoint_motor2 = velocidade_filtrada;
      
      float limite_hardware = (float)(1000U - PWM_MAX);
      
      if (setpoint_motor1 > limite_hardware) {
        float excesso_spin = setpoint_motor1 - limite_hardware; 
        setpoint_motor1 = limite_hardware;
        
        if (excesso_spin > setpoint_motor2) {
          setpoint_motor2 = 0.0f;
        } else {
          setpoint_motor2 = setpoint_motor2 - excesso_spin;
        }
      }

      // =====================================================================
      // MÁQUINA DE TEMPORIZAÇÃO DE 5 Hz (Período = 200 ms = 40 ciclos de 5 ms)
      // =====================================================================
      if (ciclo_pi < 38U) 
      {
        // --- CICLOS 0 A 37 (0 a 190 ms): Motores alimentados normalmente ---
        
        // (Opcional em bancada sem motor): Para acompanhar o potenciômetro em malha aberta,
        // descomente as duas linhas abaixo. Quando ativar o PI no Ciclo 39, deixe-as comentadas:
        saida_pid_motor1 = setpoint_motor1;
        saida_pid_motor2 = setpoint_motor2;

        uint16_t ccr_motor1 = (uint16_t)MAX(1000.0f - saida_pid_motor1, (float)PWM_MAX);
        uint16_t ccr_motor2 = (uint16_t)MAX(1000.0f - saida_pid_motor2, (float)PWM_MAX);

        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_motor1);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_motor2);

        // Posiciona o trigger na metade do tempo de chave aberta (off-time) do Motor 1
        // Aqui o diodo de roda livre está conduzindo em 1 kHz (mede a tensão do barramento)
        uint16_t ccr_trigger_adc = ccr_motor1 / 2U;
        if (ccr_trigger_adc < 50U) ccr_trigger_adc = 100U;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, ccr_trigger_adc);

        ciclo_pi++;
      }
      else if (ciclo_pi == 38U) 
      {
        // --- CICLO 38 (Aos 195 ms): 1ª Medição (Barramento) e Abertura por 5 ms ---
        
        // 1ª Medição: Antes de desligar o PWM de 1 kHz, o ADC Injetado acabou de ler
        // a tensão com o diodo de roda livre conduzindo (Tensão Instantânea do Barramento)
        uint16_t vbus_medido_motor1 = (uint16_t)MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1), 0, ADC_ESCALA, 0, 1000);
        uint16_t vbus_medido_motor2 = (uint16_t)MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2), 0, ADC_ESCALA, 0, 1000);

        // Atualiza a referência de barramento com suavização contra ruído de escovas,
        // garantindo que a fonte esteja energizada (> LIMIAR_MIN_VBUS)
        if (vbus_medido_motor1 > LIMIAR_MIN_VBUS) {
          if (vbus_ref_motor1 > LIMIAR_MIN_VBUS) {
            vbus_ref_motor1 = (uint16_t)((0.80f * (float)vbus_ref_motor1) + (0.20f * (float)vbus_medido_motor1));
          } else {
            vbus_ref_motor1 = vbus_medido_motor1;
          }
        }

        if (vbus_medido_motor2 > LIMIAR_MIN_VBUS) {
          if (vbus_ref_motor2 > LIMIAR_MIN_VBUS) {
            vbus_ref_motor2 = (uint16_t)((0.80f * (float)vbus_ref_motor2) + (0.20f * (float)vbus_medido_motor2));
          } else {
            vbus_ref_motor2 = vbus_medido_motor2;
          }
        }

        // Corta os PWMs para iniciar a janela de 5 ms de descarga da corrente do indutor
        // (zera_pwm já mantém o Canal 4 em 500 para o ADC Injetado continuar amostrando)
        zera_pwm();

        ciclo_pi++;
      }
      else 
      {
        // --- CICLO 39 (Aos 200 ms): 2ª Medição (EMF), Cálculo do PI (5 Hz) e Religação ---
        
        // Após 5 ms de chave aberta, a corrente do diodo caiu a zero.
        // A função emf() faz a 2ª medição (Vbus - Vemf) e calcula a diferença contra vbus_ref_motor1/2
        emf();

        float emf_medida_motor1 = (float)emf_motor1;
        float emf_medida_motor2 = (float)emf_motor2;

        // Cálculo do PI a 5 Hz (Descomente quando for fechar a malha com os motores):
        // saida_pid_motor1 = calcular_PID(&pid_motor1, setpoint_motor1, emf_medida_motor1);
        // saida_pid_motor2 = calcular_PID(&pid_motor2, setpoint_motor2, emf_medida_motor2);

        // BYPASS PARA BANCADA (Comente as duas linhas abaixo quando descomentar o calcular_PID acima):
        saida_pid_motor1 = setpoint_motor1;
        saida_pid_motor2 = setpoint_motor2;

        // Publica amostra recém-calculada (5 Hz) para a telemetria na StartTaskIHM (no-op se desativado)
        log_pid_publicar_amostra(setpoint_motor1, emf_medida_motor1, saida_pid_motor1);

        // Religa imediatamente os PWMs com a nova saída calculada pelo PI
        uint16_t ccr_motor1 = (uint16_t)MAX(1000.0f - saida_pid_motor1, (float)PWM_MAX);
        uint16_t ccr_motor2 = (uint16_t)MAX(1000.0f - saida_pid_motor2, (float)PWM_MAX);

        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_motor1);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_motor2);

        uint16_t ccr_trigger_adc = ccr_motor1 / 2U;
        if (ccr_trigger_adc < 50U) ccr_trigger_adc = 100U;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, ccr_trigger_adc);

        // Reinicia o ciclo de 200 ms (5 Hz)
        ciclo_pi = 0;
      }

    } else {
      // 1. Corta imediatamente o chaveamento de potência (CCR = 1000 na lógica invertida)
      //    e já mantém o canal fantasma (CH4) em 500 para o ADC Injetado funcionar na calibração
      zera_pwm();

      // 2. Reseta a memória integral dos controladores PI (Motor 1 e Motor 2)
      resetar_PID(&pid_motor1);
      resetar_PID(&pid_motor2);

      // 3. Zera as saídas de controle, o contador de ciclo de 5 Hz e a memória do filtro IIR
      saida_pid_motor1 = 0.0f;
      saida_pid_motor2 = 0.0f;
      ciclo_pi = 0;
      velocidade_filtrada = 0.0f;
      spin_filtrado = 0.0f;
      log_pid_descartar_pendente();
    }
    
    tick_controle += periodo_controle_ms;
    osDelayUntil(tick_controle);
  }
  /* USER CODE END StartTaskControle */
}

/* USER CODE BEGIN Header_StartTaskIHM */
/**
* @brief Function implementing the TaskIHM thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskIHM */
void StartTaskIHM(void *argument)
{
  /* USER CODE BEGIN StartTaskIHM */
  /* Infinite loop */
  uint32_t tick_ihm = osKernelGetTickCount();
  for(;;)
  {
    verifica_botao(); 
    
    if (sistema_liberado == SISTEMA_TRAVADO) { 
      inicializacao();
    }

    // Executa a aquisição sincronizada do PID (5 Hz) e formatação CSV (no-op se desativado)
    rotina_log_pid();

    /*
    // Só envia os textos para a tela a cada 300 ms (15 * 20 ms)
    divisor_lcd++;
    if (divisor_lcd >= 15) {
        atualiza_display();
        divisor_lcd = 0;
    }
    */
    tick_ihm += periodo_ihm_ms;
    osDelayUntil(tick_ihm);
  }
  /* USER CODE END StartTaskIHM */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */