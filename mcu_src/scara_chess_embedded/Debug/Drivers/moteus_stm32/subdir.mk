################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/moteus_stm32/moteus.c \
../Drivers/moteus_stm32/moteus_can.c \
../Drivers/moteus_stm32/moteus_protocol.c 

OBJS += \
./Drivers/moteus_stm32/moteus.o \
./Drivers/moteus_stm32/moteus_can.o \
./Drivers/moteus_stm32/moteus_protocol.o 

C_DEPS += \
./Drivers/moteus_stm32/moteus.d \
./Drivers/moteus_stm32/moteus_can.d \
./Drivers/moteus_stm32/moteus_protocol.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/moteus_stm32/%.o Drivers/moteus_stm32/%.su Drivers/moteus_stm32/%.cyclo: ../Drivers/moteus_stm32/%.c Drivers/moteus_stm32/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/moteus_stm32 -I../Drivers/tmc2240_stm32/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/BSP/STM32G4xx_Nucleo -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../Drivers/oled/include -I../Drivers/oled/u8g2 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-moteus_stm32

clean-Drivers-2f-moteus_stm32:
	-$(RM) ./Drivers/moteus_stm32/moteus.cyclo ./Drivers/moteus_stm32/moteus.d ./Drivers/moteus_stm32/moteus.o ./Drivers/moteus_stm32/moteus.su ./Drivers/moteus_stm32/moteus_can.cyclo ./Drivers/moteus_stm32/moteus_can.d ./Drivers/moteus_stm32/moteus_can.o ./Drivers/moteus_stm32/moteus_can.su ./Drivers/moteus_stm32/moteus_protocol.cyclo ./Drivers/moteus_stm32/moteus_protocol.d ./Drivers/moteus_stm32/moteus_protocol.o ./Drivers/moteus_stm32/moteus_protocol.su

.PHONY: clean-Drivers-2f-moteus_stm32

