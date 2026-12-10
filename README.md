# Projeto de um controlador sensorless microcontrolado para 2 motores CC com alimentação 180 Vcc 

- STM32F411
- Compilador Arm GNU Toolchain
- Cmake
- STlink
- Ninja


- A pasta Gerador PWM é apenas um código teste para gerar sinais em dois canais PWM e um botão que altera a frequência do PWM
- A pasta TCC é efetivamente o código completo

---

## Aquisição e Exportação de Dados do PID (Telemetria para MATLAB)

O firmware possui um módulo dedicado de telemetria em `tcc/Core/Inc/log_pid.h` e `tcc/Core/Src/log_pid.c`, chamado a partir da `StartTaskIHM` (50 Hz / 20 ms) em `tcc/Core/Src/freertos.c` e sincronizado com o controlador PI na `StartTaskControle` (`ciclo_pi == 39`, a 5 Hz / 200 ms) por meio de variáveis ponte `volatile` e da flag `novo_dado_pid`.

Por padrão, o logger captura **150 amostras** (`MAX_AMOSTRAS_LOG = 150U`, equivalente a **30 segundos** a 5 Hz) do **Motor 1** (`setpoint_motor1`, `emf_motor1`, `saida_pid_motor1` e `erro = setpoint - velocidade_atual`) e formata o resultado no buffer global `relatorio_pid_csv` com o cabeçalho:

```text
t_ms,setpoint,velocidade_atual,saida_pid,erro
```

> **Nota sobre o `bypass` de bancada:** antes de levantar a resposta em malha fechada com os motores conectados, lembre-se de descomentar `calcular_PID(...)` e comentar o bloco de bypass (`saida_pid_motor1 = setpoint_motor1;`) em `StartTaskControle` (`tcc/Core/Src/freertos.c`).

---

### 1. Como Ativar e Desativar a Funcionalidade (Versão Final Eficiente)

Todo o código do logger (`#include <stdio.h>`, `#include <string.h>`, `struct`, vetores globais, buffer CSV, variáveis ponte e funções) está encapsulado por `#ifdef HABILITAR_LOG_PID ... #endif` em `tcc/Core/Inc/log_pid.h` e `tcc/Core/Src/log_pid.c`. Quando desativado, as chamadas em `tcc/Core/Src/freertos.c` são substituídas automaticamente por macros vazias (`((void)0)`).

- **Para ativar (ensaios em bancada):** mantenha a macro descomentada no topo de `tcc/Core/Inc/log_pid.h`:
  ```c
  #define HABILITAR_LOG_PID
  ```
- **Para desativar na versão final do TCC (0 bytes de RAM/Flash e 0 ciclos de CPU):** basta comentar essa única linha em `tcc/Core/Inc/log_pid.h` e recompilar o projeto:
  ```c
  // #define HABILITAR_LOG_PID
  ```
- **Para alterar a duração do ensaio:** ajuste `#define MAX_AMOSTRAS_LOG 150U` em `tcc/Core/Inc/log_pid.h` (cada amostra equivale a `200 ms`). O tamanho do buffer `relatorio_pid_csv` é recalculado automaticamente.

---

### 2. Como Iniciar e Acompanhar a Captura na Bancada (VS Code Debug / Live Watch)

1. Compile o firmware no perfil **Debug** e inicie a sessão **Debug STM32** (ST-Link + OpenOCD, `F5` no VS Code dentro da pasta `tcc/`).
2. Adicione as seguintes variáveis globais ao **Live Watch** (ou **Watch**):
   - `gravacao_ativa` — inicia em `0`; altere para `1` para disparar a gravação.
   - `indice_log` — acompanha o progresso em tempo real (`0` até `150`).
   - `log_pronto_exportar` — muda para `1` automaticamente quando as 150 amostras forem coletadas e o CSV estiver formatado.
   - `tamanho_relatorio_csv` — quantidade exata de bytes válidos escritos em `relatorio_pid_csv`.
   - `sistema_liberado` — deve estar em `1` (`SISTEMA_LIBERADO`) para que a gravação avance.
3. *(Opcional)* Coloque um **Breakpoint** na linha `log_pronto_exportar = 1U;` dentro de `rotina_log_pid()` em `tcc/Core/Src/log_pid.c` para pausar a CPU automaticamente no instante em que o ensaio terminar.
4. Libere o acionamento normalmente (potenciômetros zerados + clique no botão físico -> `sistema_liberado == 1`).
5. No **Live Watch**, altere `gravacao_ativa` de `0` para `1` e aplique o degrau/variação desejada nos potenciômetros.
6. Aguarde ~30 s até `indice_log == 150`, `gravacao_ativa == 0` e `log_pronto_exportar == 1`.
7. Pause o depurador (caso não esteja usando Breakpoint) para exportar os dados com segurança.
8. **Para realizar um novo ensaio sem resetar o STM32:** após retomar a execução, basta alterar `gravacao_ativa` para `1` novamente no Live Watch. A rotina reinicia `indice_log`, zera `log_pronto_exportar` e limpa `relatorio_pid_csv` automaticamente antes de iniciar a nova captura.

---

### 3. Como Exportar o CSV para o Computador

#### Opção A — VS Code Debug Console (GDB) *(Recomendado)*

Com o microcontrolador pausado após `log_pronto_exportar == 1`, abra a aba **Debug Console** do VS Code e execute um dos comandos abaixo:

1. **Salvando diretamente em arquivo `.csv` (tamanho exato, sem bytes nulos ao final):**
   ```gdb
   dump binary memory ensaio_pid.csv relatorio_pid_csv (relatorio_pid_csv + tamanho_relatorio_csv)
   ```
   Ou, alternativamente, salvando o buffer inteiro:
   ```gdb
   dump binary memory ensaio_pid.csv relatorio_pid_csv (relatorio_pid_csv + sizeof(relatorio_pid_csv))
   ```
   > O arquivo `ensaio_pid.csv` será salvo no diretório de trabalho da sessão de debug (`tcc/`). Usar `tamanho_relatorio_csv` evita bytes `0x00` excedentes ao final do arquivo, garantindo importação limpa no MATLAB.

2. **Alternativa imprimindo o CSV diretamente no Debug Console (para copiar e colar):**
   ```gdb
   set print elements 0
   printf "%s\n", relatorio_pid_csv
   ```

#### Opção B — STM32CubeProgrammer (Leitura Direta da RAM)

1. Descubra o endereço inicial em RAM de `relatorio_pid_csv`:
   - Pelo Debug Console do GDB: `p/x &relatorio_pid_csv` (ex.: `0x20001a40`), **ou**
   - Pesquisando por `relatorio_pid_csv` no arquivo de mapa `tcc/build/Debug/tcc.map`.
2. Anote também o tamanho em bytes (`tamanho_relatorio_csv`, ou o tamanho total `sizeof(relatorio_pid_csv)` = `6664` bytes / `0x1A08` para 150 amostras).
3. Feche a sessão de debug no VS Code (para liberar o ST-Link) e abra o **STM32CubeProgrammer**.
4. Conecte-se à placa via **ST-LINK (SWD)** no modo **Hot Plug** (sem resetar o microcontrolador, para não perder os dados da RAM!).
5. No menu **Memory & File Editing**:
   - Em **Address**, informe o endereço hexadecimal de `relatorio_pid_csv` (ex.: `0x20001A40`).
   - Em **Size**, informe o tamanho em hexadecimal (ex.: o valor de `tamanho_relatorio_csv` ou `0x1A08`).
   - Clique em **Read** e depois em **Save As...** salvando o arquivo como `ensaio_pid.csv`.

---

### 4. Script de Exemplo no MATLAB

Salve o script abaixo na mesma pasta do arquivo `ensaio_pid.csv` e execute-o no MATLAB para gerar os gráficos de validação experimental do controlador PID:

```matlab
%% Validação Experimental do Controlador PI/PID - Motor 1
clear; clc; close all;

% Importa o CSV exportado do STM32F411
dados = readtable('ensaio_pid.csv');

% Converte o tempo de milissegundos para segundos
t_s = dados.t_ms / 1000;

figure('Name', 'Validacao Experimental PID - Motor 1', 'Color', 'w');

% 1) Setpoint vs. Velocidade Atual (Back-EMF normalizada)
subplot(3, 1, 1);
plot(t_s, dados.setpoint, '--r', 'LineWidth', 1.5); hold on;
plot(t_s, dados.velocidade_atual, 'b', 'LineWidth', 1.5);
grid on;
ylabel('Velocidade (norm.)');
title('Resposta do Controlador PID (Motor 1)');
legend('Setpoint', 'Velocidade Atual (Back-EMF)', 'Location', 'best');

% 2) Esforço de Controle (Saída do PID)
subplot(3, 1, 2);
plot(t_s, dados.saida_pid, 'Color', [0.0 0.5 0.0], 'LineWidth', 1.5);
grid on;
ylabel('Saída PID (0-800)');
title('Esforço de Controle Aplicado ao PWM');

% 3) Erro de Controle (com sinal - permite visualizar sobressinal/overshoot)
subplot(3, 1, 3);
plot(t_s, dados.erro, 'm', 'LineWidth', 1.5); hold on;
yline(0, ':k', 'LineWidth', 1.0);
grid on;
xlabel('Tempo (s)');
ylabel('Erro (SP - PV)');
title('Erro de Rastreamento (Setpoint - Velocidade Atual)');
```

