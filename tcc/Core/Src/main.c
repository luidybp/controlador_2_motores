/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h" // Biblioteca da camada CMSIS-OS do FreeRTOS
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//#include <stdio.h>   // Descomentar quando reativar o LCD (usado pela função snprintf em atualiza_display)
//#include "lcd_i2c.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Constantes compartilhadas (PWM_MAX, ALPHA_IIR, ADC_ESCALA, SHUNT_LIMITE_8A, MAP) estão em main.h
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// aqui ficam as variaveis globais

//Leituras ADC
  uint32_t pot1 = 0;
  uint32_t pot2 = 0;
  uint32_t shunt = 0;
  uint32_t emfmot1 = 0;
  uint32_t emfmot2 = 0;
  uint16_t tensao_barramento1 = 0; // Referência do barramento lida no canal injetado do Motor 1 (ADC_INJECTED_RANK_1)
  uint16_t tensao_barramento2 = 0; // Referência do barramento lida no canal injetado do Motor 2 (ADC_INJECTED_RANK_2)

// valores do filtro
float pot1_fiir = 0;
float pot2_fiir = 0;

// Vetor preenchido via DMA para as 3 leituras regulares do ADC1 (ordem dos Ranks):
// [0] -> Rank 1 (PA5 / ADC_CHANNEL_5): pot1 (Velocidade)
// [1] -> Rank 2 (PA6 / ADC_CHANNEL_6): pot2 (Spin / Efeito)
// [2] -> Rank 3 (PA4 / ADC_CHANNEL_4): shunt (Sensor de corrente)
volatile uint16_t valores_adc[3];

// Estado atual da máquina de estados do sistema (botão, telas e falhas) - enum definido em main.h
volatile EstadoSistema_t estado_sistema = ESTADO_INICIALIZANDO;

// Status de liberação do acionamento de potência dos motores - enum definido em main.h
volatile StatusLiberacao_t sistema_liberado = SISTEMA_TRAVADO;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
// Protótipos das funções compartilhadas (verifica_botao, inicializacao, funcao_51, emf, zera_pwm) estão em main.h
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  zera_pwm(); // Zera os PWMs antes de iniciar o sistema
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); 
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  // Liga o ADC no modo DMA e o modo injetado, verificando se houve erro na inicialização
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)valores_adc, 3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
  * @brief  Função para verificar o estado do botão com lógica de debounce.
  * Gerencia a transição da máquina de estados (estado_sistema).
  * @retval None
  */
void verifica_botao(void) 
{
    GPIO_PinState leitura_atual = HAL_GPIO_ReadPin(bot_GPIO_Port, bot_Pin);
    static uint8_t contador = 0; 
    static uint8_t trava = 0;       

    if (leitura_atual == GPIO_PIN_RESET) 
    { 
        if (contador < 4U)
        {
            contador++;
        }
        
        if (contador > 3U && trava == 0U) 
        {
            // Avalia o ESTADO ATUAL para decidir a transição correta
            switch (estado_sistema) 
            {
                case ESTADO_PRONTO: // Estava PRONTO e o botão foi pressionado
                    sistema_liberado = SISTEMA_LIBERADO;
                    estado_sistema = ESTADO_RODANDO_TELA_ENTRADAS; // Liga sistema e vai para Tela 1
                    break;

                case ESTADO_RODANDO_TELA_ENTRADAS: // Rodando na Tela 1 -> Vai para Tela 2
                    estado_sistema = ESTADO_RODANDO_TELA_MOTORES;
                    break;

                case ESTADO_RODANDO_TELA_MOTORES: // Rodando na Tela 2 -> Volta para Tela 1
                    estado_sistema = ESTADO_RODANDO_TELA_ENTRADAS;
                    break;

                case ESTADO_FALHA_SOBRECORRENTE: // Estava em FALHA e o operador apertou o botão para reconhecer
                    sistema_liberado = SISTEMA_TRAVADO;
                    estado_sistema = ESTADO_AGUARDANDO_ZERO; // Limpa erro e exige zerar potes novamente
                    break;

                default:
                    break;
            }
            
            trava = 1;
        }
    } 
    else 
    {
        contador = 0; 
        trava = 0;       
    }
}

/**
  * @brief  Garante a segurança de inicialização do lançador.
  * Exige que ambos os potenciômetros estejam zerados para liberar o sistema.
  * @retval None
  */
void inicializacao(void) 
{
    static uint32_t soma1 = 0;
    static uint32_t soma2 = 0;
    static uint8_t amostras_coletadas = 0;

    // Fotografa o DMA localmente para evitar Race Condition
    uint16_t raw_pot1 = valores_adc[0];
    uint16_t raw_pot2 = valores_adc[1];

    pot1 = (uint32_t)MAP((int32_t)raw_pot1, 0, ADC_ESCALA, 0, (int32_t)(1000U - PWM_MAX));
    pot2 = (uint32_t)MAP((int32_t)raw_pot2, 0, ADC_ESCALA, 0, 1000);

    // Se estiver em falha (ANSI 50/51), mantém os acumuladores zerados e aguarda reconhecimento
    if (estado_sistema == ESTADO_FALHA_SOBRECORRENTE) 
    {
        soma1 = 0;
        soma2 = 0;
        amostras_coletadas = 0;
        return;
    }

    // Verifica se ambos os potenciômetros estão zerados (abaixo de 5%)
    if (pot1 < 50 && pot2 < 50) 
    {
        // Enquanto não tiver completado as 4 leituras reais (leva 4 * 20ms = 80ms no boot)
        if (amostras_coletadas < 4) 
        {
            soma1 += (uint32_t)MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1), 0, ADC_ESCALA, 0, 1000);
            soma2 += (uint32_t)MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2), 0, ADC_ESCALA, 0, 1000);
            amostras_coletadas++;

            // Quando atingir a 4ª amostra diferente, fecha a média e libera para o estado PRONTO
            if (amostras_coletadas == 4) 
            {
                tensao_barramento1 = (uint16_t)(soma1 / 4);
                tensao_barramento2 = (uint16_t)(soma2 / 4);
                estado_sistema = ESTADO_PRONTO; // Pronto para iniciar (aguardando clique no botão)
            }
        }
        else 
        {
            // Já calibrou as 4 amostras, mantém em PRONTO aguardando o botão
            estado_sistema = ESTADO_PRONTO;
        }
    } 
    else 
    {
        // Se o usuário mexer no potenciômetro antes de apertar o botão, reseta a calibração e trava
        soma1 = 0;
        soma2 = 0;
        amostras_coletadas = 0;
        estado_sistema = ESTADO_AGUARDANDO_ZERO; // Travado: exige zerar potenciômetros
    }
}
   
/**
  * @brief  Proteção ANSI 51 - Monitoramento de sobrecorrente temporizada.
  * Desliga as saídas se a corrente exceder 8A por 25 ciclos consecutivos (25 x 5 ms = 125 ms).
  * @retval None
  */
void funcao_51(void)
{
    static uint8_t contador_sobrecorrente = 0;

    shunt = valores_adc[2];

    if (shunt > SHUNT_LIMITE_8A) 
    {
        if (contador_sobrecorrente < CICLOS_TRIP_ANSI51)
        {
            contador_sobrecorrente++;
        }

        if (contador_sobrecorrente >= CICLOS_TRIP_ANSI51) 
        {
            zera_pwm();    
            sistema_liberado = SISTEMA_TRAVADO;
            estado_sistema = ESTADO_FALHA_SOBRECORRENTE;
            // TODO: Tela indicando desarme por sobrecorrente temporizada
        }
    }
    else 
    {
        contador_sobrecorrente = 0;
    }
}

/**
  * @brief  Realiza a leitura da Força Eletromotriz (Back-EMF) através dos canais injetados.
  * @retval None
  */
void emf(void)
{
    // A 1ª medição (tensao_barramento1/2) foi salva no ciclo 38 (com o diodo conduzindo = Vbus).
    // A 2ª medição é feita agora (com o motor desligado há 5 ms = Vbus - Vbemf).
    // Subtraindo uma da outra, isolamos exatamente a Força Contra-Eletromotriz do motor.
    int32_t leitura_m1 = (int32_t)tensao_barramento1 - MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1), 0, ADC_ESCALA, 0, 1000);
    int32_t leitura_m2 = (int32_t)tensao_barramento2 - MAP((int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2), 0, ADC_ESCALA, 0, 1000);

    // Proteção contra Underflow: se a conta deu negativo, trava em 0
    if (leitura_m1 < 0) leitura_m1 = 0;
    if (leitura_m2 < 0) leitura_m2 = 0;

    emfmot1 = (uint32_t)leitura_m1;
    emfmot2 = (uint32_t)leitura_m2;

    // Se o comando do motor for nulo/estiver parado, força velocidade estimada a zero
    if (pot1_fiir < 20) 
    { 
        emfmot1 = 0; 
        emfmot2 = 0; 
    }
}

/**
  * @brief  Zera ambos os sinais de PWM.
  * Como o driver Totem Pole atua de forma invertida, compare match = 1000 desliga as saídas.
  * @retval None
  */
void zera_pwm(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1000);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 1000);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 500); // Para garantir que mesmo com os motores desligados, o trigger vai continuar a gerar leitura da EMF
}

/**
  * @brief  Callback do Analog Watchdog (ANSI 50).
  * Executado instantaneamente por hardware em caso de surto crítico de corrente.
  * Zera os PWMs, bloqueia o sistema e coloca no display a atuação da função 50.
  * @param  hadc: Ponteiro para a estrutura do periférico ADC.
  * @retval None
  */
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        zera_pwm();
        sistema_liberado = SISTEMA_TRAVADO;
        estado_sistema = ESTADO_FALHA_SOBRECORRENTE;
    }
}

/**
  * @brief  Atualiza o display LCD 16x2 via I2C baseado na Máquina de Estados.
  * @details Utiliza uma lógica de "estado anterior" para evitar o flickering 
  * causado por limpezas de tela desnecessárias.
  * @retval None
  */
  /*
void atualiza_display(void) 
{
    static EstadoSistema_t estado_anterior = ESTADO_NENHUM; // Começa num estado sentinela para forçar a primeira limpeza
    char linha1[17]; // 16 caracteres do LCD + '\0'
    char linha2[17];

    // Se o estado mudou, limpa o display para não sobrepor caracteres
    if (estado_sistema != estado_anterior) 
    {
        lcd_clear();
        estado_anterior = estado_sistema;
    }

    switch (estado_sistema) 
    {
        case ESTADO_AGUARDANDO_ZERO: // AGUARDANDO ZERO (Segurança Inicial) - max 16 chars por linha
            lcd_put_cur(0, 0); // Linha 0, Coluna 0
            lcd_send_string("TRAVA SEGURANCA ");
            lcd_put_cur(1, 0); // Linha 1, Coluna 0
            lcd_send_string("Zere Vel e Spin ");
            break;

        case ESTADO_PRONTO: // PRONTO PARA INICIAR
            lcd_put_cur(0, 0);
            lcd_send_string("SISTEMA PRONTO  ");
            lcd_put_cur(1, 0);
            lcd_send_string("Aperte o Botao  ");
            break;

        case ESTADO_RODANDO_TELA_ENTRADAS: // TELA 1: Parâmetros de Entrada (O que o usuário quer)
            // Converte pot1_fiir (0 a 800) para 0-100% da velocidade máxima permitida e pot2_fiir (0 a 1000) para 0-100%
            snprintf(linha1, sizeof(linha1), "Vel.: %3d%%      ", (int)(pot1_fiir * 100.0f / (float)(1000U - PWM_MAX)));
            snprintf(linha2, sizeof(linha2), "Spin: %3d%%      ", (int)(pot2_fiir / 10.0f));

            lcd_put_cur(0, 0);
            lcd_send_string(linha1);
            lcd_put_cur(1, 0);
            lcd_send_string(linha2);
            break;

        case ESTADO_RODANDO_TELA_MOTORES: // TELA 2: Leitura Real (O que os motores estão a fazer)
            // Mostra o valor puro da Força Contra-Eletromotriz
            snprintf(linha1, sizeof(linha1), "Motor 1: %4d   ", (int)emfmot1);
            snprintf(linha2, sizeof(linha2), "Motor 2: %4d   ", (int)emfmot2);

            lcd_put_cur(0, 0);
            lcd_send_string(linha1);
            lcd_put_cur(1, 0);
            lcd_send_string(linha2);
            break;

        case ESTADO_FALHA_SOBRECORRENTE: // TELA DE FALHA CRÍTICA (ANSI 50/51)
            lcd_put_cur(0, 0);
            lcd_send_string("FALHA ELETRICA! ");
            lcd_put_cur(1, 0);
            lcd_send_string("Sobrecorrente   ");
            break;

        default:
            break;
    }
}

*/


/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM10 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM10) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  sistema_liberado = SISTEMA_TRAVADO;
  desliga_pwm_emergencia();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
