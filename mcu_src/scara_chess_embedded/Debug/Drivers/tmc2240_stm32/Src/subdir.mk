################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/tmc2240_stm32/Src/TMC2240.c 

OBJS += \
./Drivers/tmc2240_stm32/Src/TMC2240.o 

C_DEPS += \
./Drivers/tmc2240_stm32/Src/TMC2240.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/tmc2240_stm32/Src/%.o Drivers/tmc2240_stm32/Src/%.su Drivers/tmc2240_stm32/Src/%.cyclo: ../Drivers/tmc2240_stm32/Src/%.c Drivers/tmc2240_stm32/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/moteus_stm32 -I../Drivers/tmc2240_stm32/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/BSP/STM32G4xx_Nucleo -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../Drivers/oled/include -I../Drivers/oled/u8g2 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-tmc2240_stm32-2f-Src

clean-Drivers-2f-tmc2240_stm32-2f-Src:
	-$(RM) ./Drivers/tmc2240_stm32/Src/TMC2240.cyclo ./Drivers/tmc2240_stm32/Src/TMC2240.d ./Drivers/tmc2240_stm32/Src/TMC2240.o ./Drivers/tmc2240_stm32/Src/TMC2240.su

.PHONY: clean-Drivers-2f-tmc2240_stm32-2f-Src

