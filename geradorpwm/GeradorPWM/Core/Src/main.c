/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Teste manual simultâneo dos dois motores via potenciômetro
  *                   e rotina preservada de mapeamento de Vds (Back-EMF)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX(a,b) (((a)>(b))?(a):(b))
#define MAP(x, in_min, in_max, out_min, out_max) (((int32_t)(x) - (int32_t)(in_min)) * ((int32_t)(out_max) - (int32_t)(out_min)) / ((int32_t)(in_max) - (int32_t)(in_min)) + (int32_t)(out_min))
#define ADC_MAX_VAL 4095U

// ============================================================================
// SELEÇÃO DE MODO DE OPERAÇÃO
// - Descomentado: Teste manual simultâneo dos 2 motores via potenciômetro (PA5)
// - Comentado:    Rotina automática de mapeamento de Vds (botão PB15)
// ============================================================================
#define MODO_TESTE_MANUAL

#ifdef MODO_TESTE_MANUAL
#define ZONA_MORTA_POT  15U  // Abaixo de ~2% força corte total (evita pulsos por ruído no zero)
#else
// Parâmetros do Mapeamento de Vds (Back-EMF)
#define DUTY_MIN_TESTE  10U  // Começa em 10%
#define DUTY_MAX_TESTE  80U  // Vai até 80% (compatível com pwm_max = 200). Mude para 100U se desejar ir até 100%
#define PASSO_DUTY      5U   // Sobe de 5% em 5%
#define NUM_PONTOS      (((DUTY_MAX_TESTE - DUTY_MIN_TESTE) / PASSO_DUTY) + 1U)
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
volatile uint16_t valores_adc[1];  // Recebe a leitura contínua do Canal 5 (PA5) via DMA

#ifdef MODO_TESTE_MANUAL
// Variáveis para o teste manual simultâneo com potenciômetro (PA5)
uint16_t pwm_max = 200U;           // Limite de segurança (CCR mínimo = 200 -> máx. 80% de duty cycle)
uint16_t pot1 = 0U;                // Valor mapeado do potenciômetro (0 a 800)
float pot1_fiir = 0.0f;            // Saída do filtro passa-baixas IIR
float alpha = 0.05f;               // Coeficiente de suavização do filtro IIR
#else
// Variáveis da rotina automática de mapeamento de Vds (Back-EMF)
uint8_t estado_botao_anterior = 1U; // GPIO_PULLUP (1 = solto, 0 = apertado)

// Matriz de armazenamento:
// Coluna [0] = % do Duty Cycle (10, 15, 20...)
// Coluna [1] = Valor bruto do ADC lido no Vds (0 a 4095)
// Coluna [2] = Valor normalizado (0 a 1000), igual ao código principal
volatile uint16_t matriz_mapeamento[NUM_PONTOS][3];

volatile uint8_t mapeamento_concluido = 0U;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
void desliga_motores(void);
#ifndef MODO_TESTE_MANUAL
void executar_mapeamento_vds(void);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief Desliga os MOSFETs imediatamente (Lógica invertida do Totem-Pole:
  *        CCR = 1000 -> Pino 3.3V -> MOSFET OFF).
  * @note  Força TIM_EGR_UG para atualizar os registradores sombra sem esperar o fim
  *        do período (evita pulso espúrio de 1 ms na partida ou no corte de leitura).
  */
void desliga_motores(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1000U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 1000U);
    TIM1->EGR = TIM_EGR_UG;
}

#ifndef MODO_TESTE_MANUAL
/**
  * @brief Executa a rampa de 10% até DUTY_MAX_TESTE em passos de 5%,
  *        aguardando 3s por degrau e interrompendo por 6ms para ler Vds.
  */
void executar_mapeamento_vds(void)
{
    uint8_t indice = 0U;
    mapeamento_concluido = 0U;

    for (uint16_t duty = DUTY_MIN_TESTE; duty <= DUTY_MAX_TESTE; duty += PASSO_DUTY)
    {
        // 1. Converte a % de Duty Cycle (0 a 100%) para a escala invertida do Timer (ARR = 999)
        // Exemplo: 10% de duty -> pulso ativo de 100 ticks -> CCR = 1000 - 100 = 900
        uint16_t ccr_invertido = (uint16_t)(1000U - (duty * 10U));

        // Aplica o PWM nos canais 1 e 2
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_invertido);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_invertido);

        // 2. Aguarda 3 segundos para estabilizar a rotação e permitir leitura no tacômetro
        HAL_Delay(3000);

        // 3. Interrupção de 6 ms: Corta o PWM (abre o MOSFET) para a corrente de roda livre zerar
        desliga_motores();
        HAL_Delay(6);

        // 4. Medição do Vds ao final dos 6 ms (com o motor atuando como gerador e antes de religar o PWM)
        uint16_t leitura_adc_bruta = valores_adc[0];
        uint16_t leitura_normalizada = (uint16_t)MAP(leitura_adc_bruta, 0, ADC_MAX_VAL, 0, 1000);

        // 5. Armazena na matriz
        if (indice < NUM_PONTOS)
        {
            matriz_mapeamento[indice][0] = duty;                // % Duty Cycle
            matriz_mapeamento[indice][1] = leitura_adc_bruta;   // ADC Bruto (0 - 4095)
            matriz_mapeamento[indice][2] = leitura_normalizada; // Escala (0 - 1000)
            indice++;
        }
    }

    // Fim do ensaio: garante que o motor pare com segurança
    desliga_motores();

    // COLOQUE SEU BREAKPOINT DO DEBUG AQUI PARA LER A MATRIZ NO VS CODE!
    mapeamento_concluido = 1U;
}
#endif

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
  MX_TIM1_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */
  // Garante que o motor comece desligado (CCR = 1000) antes de ligar os canais PWM
  desliga_motores();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)valores_adc, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#ifdef MODO_TESTE_MANUAL
    // 1. Lê o potenciômetro via DMA e mapeia de 0..4095 para 0..800 (1000 - pwm_max)
    pot1 = (uint16_t)MAP(valores_adc[0], 0, ADC_MAX_VAL, 0, 1000U - pwm_max);

    // 2. Aplica o filtro digital IIR para suavizar ruídos do potenciômetro
    pot1_fiir = (alpha * (float)pot1) + ((1.0f - alpha) * pot1_fiir);
    uint16_t pot1_fiir_int = (uint16_t)pot1_fiir;

    // 3. Envia o valor invertido simultaneamente para os dois motores (PA8 e PA9)
    //    Com zona morta no início para garantir corte total (CCR = 1000) com o potenciômetro zerado
    if (pot1_fiir_int < ZONA_MORTA_POT)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1000U);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 1000U);
    }
    else
    {
        uint16_t ccr_saida = (uint16_t)MAX(1000U - pot1_fiir_int, pwm_max);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_saida);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_saida);
    }

    HAL_Delay(5);
#else
    // Aguarda o clique no botão para iniciar a bateria de testes de mapeamento
    uint8_t leitura_botao = (uint8_t)HAL_GPIO_ReadPin(bot_GPIO_Port, bot_Pin);

    if (leitura_botao == 0U && estado_botao_anterior == 1U)
    {
        HAL_Delay(50); // Debounce inicial
        if (HAL_GPIO_ReadPin(bot_GPIO_Port, bot_Pin) == GPIO_PIN_RESET)
        {
            // Inicia a rotina automática de mapeamento
            executar_mapeamento_vds();
        }
    }
    estado_botao_anterior = leitura_botao;

    HAL_Delay(10);
#endif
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 99;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_SET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : bot_Pin */
  GPIO_InitStruct.Pin = bot_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(bot_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  desliga_motores();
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
