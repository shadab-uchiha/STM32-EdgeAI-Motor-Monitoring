# STM32CubeL4 distribution or separate CMSIS core and device checkouts.
CORE ?= $(CUBE)/Drivers/CMSIS
DEVICE ?= $(CUBE)/Drivers/CMSIS/Device/ST/STM32L4xx
TEMPLATES = $(DEVICE)/Source/Templates
STARTUP = $(TEMPLATES)/gcc/startup_stm32l432xx.s $(TEMPLATES)/system_stm32l4xx.c
ARCH = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
FLAGS = $(ARCH) -DSTM32L432xx -Os -ffunction-sections -fdata-sections -I$(CORE)/Include -I$(DEVICE)/Include
LINK = --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections
HAL = $(CUBE)/Drivers/STM32L4xx_HAL_Driver
MODULES = cortex dma gpio i2c i2c_ex pwr pwr_ex rcc rcc_ex spi tim tim_ex uart uart_ex flash flash_ex
DRIVERS = $(HAL)/Src/stm32l4xx_hal.c $(addprefix $(HAL)/Src/stm32l4xx_hal_,$(addsuffix .c,$(MODULES)))
FLAGS += -Iboard -Inanoedge -DUSE_HAL_DRIVER -DARM_MATH_CM4 -I$(HAL)/Inc -I$(CORE)/DSP/Include
LIBS = "$(NEAI)" $(CORE)/DSP/Lib/GCC/libarm_cortexM4lf_math.a -lm
LINK += -u _printf_float

.PHONY: all motor
all: motor

build:
	mkdir build

motor: | build
	arm-none-eabi-gcc $(FLAGS) $(LINK) -Tboard/STM32L432KCUX_FLASH.ld -Wl,-Map=build/motor.map $(STARTUP) $(wildcard firmware/*.c board/*.c) $(DRIVERS) $(LIBS) -o build/motor.elf
	arm-none-eabi-objcopy -O binary build/motor.elf build/motor.bin
	arm-none-eabi-size build/motor.elf
