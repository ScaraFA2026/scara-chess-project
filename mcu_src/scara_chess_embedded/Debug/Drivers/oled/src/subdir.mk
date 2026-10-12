################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/oled/src/oled.c 

OBJS += \
./Drivers/oled/src/oled.o 

C_DEPS += \
./Drivers/oled/src/oled.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/oled/src/%.o Drivers/oled/src/%.su Drivers/oled/src/%.cyclo: ../Drivers/oled/src/%.c Drivers/oled/src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/moteus_stm32 -I../Drivers/tmc2240_stm32/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/BSP/STM32G4xx_Nucleo -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../Drivers/oled/include -I../Drivers/oled/u8g2 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-oled-2f-src

clean-Drivers-2f-oled-2f-src:
	-$(RM) ./Drivers/oled/src/oled.cyclo ./Drivers/oled/src/oled.d ./Drivers/oled/src/oled.o ./Drivers/oled/src/oled.su

.PHONY: clean-Drivers-2f-oled-2f-src

