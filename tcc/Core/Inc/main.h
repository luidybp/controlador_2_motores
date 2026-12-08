/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/**
  * @brief Estados possíveis da máquina de estados do controlador.
  */
typedef enum {
  ESTADO_INICIALIZANDO = 0,       // Boot inicial, antes da primeira verificação dos potenciômetros
  ESTADO_AGUARDANDO_ZERO,         // Trava de segurança: exige zerar potenciômetros
  ESTADO_PRONTO,                  // Calibrado e zerado: aguardando clique no botão para liberar
  ESTADO_RODANDO_TELA_ENTRADAS,   // Operando: display mostra Velocidade e Spin (Tela 1)
  ESTADO_RODANDO_TELA_MOTORES,    // Operando: display mostra Back-EMF dos motores (Tela 2)
  ESTADO_FALHA_SOBRECORRENTE,     // Desarme por proteção ANSI 50/51: aguarda reconhecimento no botão
  ESTADO_NENHUM = 255             // Valor sentinela para forçar limpeza inicial do LCD
} EstadoSistema_t;

/**
  * @brief Status de liberação do acionamento de potência dos motores.
  */
typedef enum {
  SISTEMA_TRAVADO = 0,            // Motores bloqueados (PWM zerado)
  SISTEMA_LIBERADO = 1            // Motores liberados para girar
} StatusLiberacao_t;

/**
  * @brief Índices do buffer DMA das conversões regulares do ADC1 (ordem dos Ranks).
  */
typedef enum {
  ADC_IDX_VELOCIDADE = 0,         // Rank 1 (PA5 / ADC_CHANNEL_5): potenciômetro de velocidade
  ADC_IDX_SPIN       = 1,         // Rank 2 (PA6 / ADC_CHANNEL_6): potenciômetro de spin
  ADC_IDX_SHUNT      = 2,         // Rank 3 (PA4 / ADC_CHANNEL_4): sensor de corrente (shunt)
  ADC_QTD_CANAIS     = 3
} AdcCanalIndex_t;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
// Resolução do ADC de 12 bits (leituras de 0 a 4095 -> 4096 níveis).
// Dividir por 4096 (em vez de 4095) permite ao compilador substituir a divisão por um
// deslocamento de bits (>> 12), muito mais rápido na CPU, com erro menor que 0,025%.
#define ADC_ESCALA 4096

// Valor máximo do PWM para tensão máxima do motor.
// A tensão do barramento é 180 Vcc e a tensão nominal do motor é 160 Vcc, portanto foi adotado
// como tensão de alimentação máxima do controlador 80% do PWM.
// Como o nosso PWM é invertido no totem pole (escala de 0 a 1000), 80% do PWM corresponde a PWM_MAX = 200.
#define PWM_MAX 200U

// Valor do alfa para o filtro IIR: quanto maior o valor, mais rápida a resposta mas maior o ruído.
#define ALPHA_IIR 0.05f

// Proteção ANSI 51 (sobrecorrente temporizada):
// 0A -> 0V (ADC = 0) | 8A -> 2,65V (ADC = 3276) | 10A -> 3,3V (ADC = 4095)
#define SHUNT_LIMITE_8A    3276U
#define CICLOS_TRIP_ANSI51 25U // 25 ciclos de 5 ms = 125 ms consecutivos acima de 8A

// Variáveis globais compartilhadas entre main.c e freertos.c
extern volatile StatusLiberacao_t sistema_liberado;
extern volatile EstadoSistema_t estado_sistema;
extern volatile uint16_t buffer_adc_dma[ADC_QTD_CANAIS];
extern uint32_t pot_velocidade;
extern uint32_t pot_spin;
extern float velocidade_filtrada;
extern float spin_filtrado;
extern uint16_t vbus_ref_motor1;
extern uint16_t vbus_ref_motor2;
extern uint32_t emf_motor1;
extern uint32_t emf_motor2;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
// Mapeia linearmente um valor (x) que está numa escala (in_min a in_max)
// para uma nova escala proporcional (out_min a out_max).
// Estamos usando a função MAP pois a leitura do ADC de 12 bits vai de 0 a 4095,
// mas estamos inserindo valores de 0 a 1000 no PWM.
// Feita como função inline com int32_t para evitar mistura de tipos com e sem sinal.
static inline int32_t MAP(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max)
{
  return ((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min;
}

/**
  * @brief  Desliga imediatamente os PWMs de potência diretamente via registradores do TIM1.
  * @note   Forçada inline para não depender de pilha (seguro mesmo em HardFault/Stack Overflow)
  *         e verifica se o clock do TIM1 já está ativo antes de acessar os registradores.
  */
__STATIC_FORCEINLINE void desliga_pwm_emergencia(void)
{
  if (__HAL_RCC_TIM1_IS_CLK_ENABLED())
  {
    TIM1->CCR1 = 1000U;      // Nível ALTO contínuo = desligado no totem pole invertido
    TIM1->CCR2 = 1000U;
    TIM1->CCR4 = 500U;
    TIM1->EGR  = TIM_EGR_UG; // Aplica imediatamente nos registradores sombra (sem esperar fim do período)
  }
}
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void verifica_botao(void);
void inicializacao(void);
void funcao_51(void);
void emf(void);
void zera_pwm(void);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define debug_Pin GPIO_PIN_13
#define debug_GPIO_Port GPIOC
#define shunt_Pin GPIO_PIN_4
#define shunt_GPIO_Port GPIOA
#define pot1_Pin GPIO_PIN_5
#define pot1_GPIO_Port GPIOA
#define pot2_Pin GPIO_PIN_6
#define pot2_GPIO_Port GPIOA
#define emf1_Pin GPIO_PIN_7
#define emf1_GPIO_Port GPIOA
#define emf2_Pin GPIO_PIN_0
#define emf2_GPIO_Port GPIOB
#define bot_Pin GPIO_PIN_15
#define bot_GPIO_Port GPIOB
#define pwm1_Pin GPIO_PIN_8
#define pwm1_GPIO_Port GPIOA
#define pwm2_Pin GPIO_PIN_9
#define pwm2_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
