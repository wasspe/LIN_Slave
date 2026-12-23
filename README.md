# LIN Slave: Servo Wiper
 
LIN slave node on an STM32F103C8T6 (Blue Pill) that moves a servo like a car wiper. It receives the mode (STOP, LOW or HIGH) from the [LIN master running FreeRTOS](https://github.com/wasspe/LIN_Master_FreeRTOS).
 
## Modes
 
| Data byte | Mode | Servo behaviour |
|---|---|---|
| `0x00` | STOP | Returns to the start position |
| `0x01` | LOW | Slow sweep, about 4.3 s back and forth |
| `0x02` | HIGH | Fast sweep, about 1.1 s back and forth |
 
Other values are ignored.
 
## Hardware
 
- STM32F103C8T6 Blue Pill
- MCP2003 LIN transceiver
- Servo motor
 
| STM32 pin | Function | Connects to |
|---|---|---|
| PB10 | USART3 TX | MCP2003 TXD |
| PB11 | USART3 RX (internal pull-up) | MCP2003 RXD |
| PB1 | Transceiver enable | MCP2003 CS |
| PA0 | TIM2 channel 1 (50 Hz PWM) | Servo signal |
 
Connect MCP2003 VBB to 12 V and LBUS to the master's LBUS. Power the servo from 5 V. All grounds must be common.
 
## LIN frame
 
9600 baud, 8N1. After the break, the slave expects:
 
| Sync | Protected ID | Data | Checksum |
|---|---|---|---|
| `0x55` | `0xB4` (ID `0x34`) | Mode | Enhanced (PID + data) |
 
Frames are received by interrupt with idle line detection. A frame is accepted when it is 5 bytes long (including the break) and its checksum is correct.
 
## Build and flash
 
Requires `arm-none-eabi-gcc`, CMake, Ninja and STM32CubeProgrammer, plus an ST-Link.
 
```bash
git clone https://github.com/wasspe/LIN_Slave.git
cd LIN_Slave
cmake --preset Debug
cmake --build --preset Debug
STM32_Programmer_CLI -c port=SWD -w build/Debug/LIN_Slave.elf -rst
```
 
## Known limitations
 
- The sync byte and ID are not checked, so any frame with a valid checksum is accepted.
- The slave sends no response to the master.
- It keeps the last mode if the master stops sending.
 
## Author
 
Mohamed Wassim Ben Ayed, ENISo Sousse
 
## Credits and license

The LIN code is based on the ControllersTech LIN tutorial. My code is under the [MIT License](LICENSE). ST HAL and CMSIS files keep their own licenses.
