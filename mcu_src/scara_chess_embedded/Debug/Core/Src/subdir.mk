################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/end_effector.c \
../Core/Src/main.c \
../Core/Src/qdd_joint.c \
../Core/Src/scara.c \
../Core/Src/scara_fsm.c \
../Core/Src/stm32g4xx_hal_msp.c \
../Core/Src/stm32g4xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32g4xx.c \
../Core/Src/tmc2240_port.c 

OBJS += \
./Core/Src/end_effector.o \
./Core/Src/main.o \
./Core/Src/qdd_joint.o \
./Core/Src/scara.o \
./Core/Src/scara_fsm.o \
./Core/Src/stm32g4xx_hal_msp.o \
./Core/Src/stm32g4xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32g4xx.o \
./Core/Src/tmc2240_port.o 

C_DEPS += \
./Core/Src/end_effector.d \
./Core/Src/main.d \
./Core/Src/qdd_joint.d \
./Core/Src/scara.d \
./Core/Src/scara_fsm.d \
./Core/Src/stm32g4xx_hal_msp.d \
./Core/Src/stm32g4xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32g4xx.d \
./Core/Src/tmc2240_port.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/moteus_stm32 -I../Drivers/tmc2240_stm32/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/BSP/STM32G4xx_Nucleo -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../Drivers/oled/include -I../Drivers/oled/u8g2 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/end_effector.cyclo ./Core/Src/end_effector.d ./Core/Src/end_effector.o ./Core/Src/end_effector.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/qdd_joint.cyclo ./Core/Src/qdd_joint.d ./Core/Src/qdd_joint.o ./Core/Src/qdd_joint.su ./Core/Src/scara.cyclo ./Core/Src/scara.d ./Core/Src/scara.o ./Core/Src/scara.su ./Core/Src/scara_fsm.cyclo ./Core/Src/scara_fsm.d ./Core/Src/scara_fsm.o ./Core/Src/scara_fsm.su ./Core/Src/stm32g4xx_hal_msp.cyclo ./Core/Src/stm32g4xx_hal_msp.d ./Core/Src/stm32g4xx_hal_msp.o ./Core/Src/stm32g4xx_hal_msp.su ./Core/Src/stm32g4xx_it.cyclo ./Core/Src/stm32g4xx_it.d ./Core/Src/stm32g4xx_it.o ./Core/Src/stm32g4xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32g4xx.cyclo ./Core/Src/system_stm32g4xx.d ./Core/Src/system_stm32g4xx.o ./Core/Src/system_stm32g4xx.su ./Core/Src/tmc2240_port.cyclo ./Core/Src/tmc2240_port.d ./Core/Src/tmc2240_port.o ./Core/Src/tmc2240_port.su

.PHONY: clean-Core-2f-Src

