# STM32 Bluepill Stepper Motor Control (DRV8825 + UART)

This project is developed for the **STM32F103C8T6 (STM32 “Bluepill”)** and controls a stepper motor using a **DRV8825** driver.  
It also uses an **external UART module** for serial communication to send motion commands.

## Hardware
- **MCU:** STM32F103C8T6 (Bluepill)
- **Stepper Driver:** DRV8825
- **Communication:** External UART module (Serial)

## Serial Commands
Commands are sent over UART as ASCII text and end with a newline (`\n`).

- **`A<angle>`** — Move to an angle (degrees)  
- **`F<frequency>`** — Set step frequency  
- **`S`** — Stop motion

### Examples
```txt
A360\n
F40000\n
S\n
