################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/oled/u8g2/oled_font_6x12.c \
../Drivers/oled/u8g2/u8g2_arc.c \
../Drivers/oled/u8g2/u8g2_bitmap.c \
../Drivers/oled/u8g2/u8g2_box.c \
../Drivers/oled/u8g2/u8g2_buffer.c \
../Drivers/oled/u8g2/u8g2_circle.c \
../Drivers/oled/u8g2/u8g2_font.c \
../Drivers/oled/u8g2/u8g2_hvline.c \
../Drivers/oled/u8g2/u8g2_intersection.c \
../Drivers/oled/u8g2/u8g2_line.c \
../Drivers/oled/u8g2/u8g2_ll_hvline.c \
../Drivers/oled/u8g2/u8g2_polygon.c \
../Drivers/oled/u8g2/u8g2_setup.c \
../Drivers/oled/u8g2/u8x8_8x8.c \
../Drivers/oled/u8g2/u8x8_byte.c \
../Drivers/oled/u8g2/u8x8_cad.c \
../Drivers/oled/u8g2/u8x8_d_ssd1362.c \
../Drivers/oled/u8g2/u8x8_display.c \
../Drivers/oled/u8g2/u8x8_gpio.c \
../Drivers/oled/u8g2/u8x8_setup.c \
../Drivers/oled/u8g2/u8x8_string.c 

OBJS += \
./Drivers/oled/u8g2/oled_font_6x12.o \
./Drivers/oled/u8g2/u8g2_arc.o \
./Drivers/oled/u8g2/u8g2_bitmap.o \
./Drivers/oled/u8g2/u8g2_box.o \
./Drivers/oled/u8g2/u8g2_buffer.o \
./Drivers/oled/u8g2/u8g2_circle.o \
./Drivers/oled/u8g2/u8g2_font.o \
./Drivers/oled/u8g2/u8g2_hvline.o \
./Drivers/oled/u8g2/u8g2_intersection.o \
./Drivers/oled/u8g2/u8g2_line.o \
./Drivers/oled/u8g2/u8g2_ll_hvline.o \
./Drivers/oled/u8g2/u8g2_polygon.o \
./Drivers/oled/u8g2/u8g2_setup.o \
./Drivers/oled/u8g2/u8x8_8x8.o \
./Drivers/oled/u8g2/u8x8_byte.o \
./Drivers/oled/u8g2/u8x8_cad.o \
./Drivers/oled/u8g2/u8x8_d_ssd1362.o \
./Drivers/oled/u8g2/u8x8_display.o \
./Drivers/oled/u8g2/u8x8_gpio.o \
./Drivers/oled/u8g2/u8x8_setup.o \
./Drivers/oled/u8g2/u8x8_string.o 

C_DEPS += \
./Drivers/oled/u8g2/oled_font_6x12.d \
./Drivers/oled/u8g2/u8g2_arc.d \
./Drivers/oled/u8g2/u8g2_bitmap.d \
./Drivers/oled/u8g2/u8g2_box.d \
./Drivers/oled/u8g2/u8g2_buffer.d \
./Drivers/oled/u8g2/u8g2_circle.d \
./Drivers/oled/u8g2/u8g2_font.d \
./Drivers/oled/u8g2/u8g2_hvline.d \
./Drivers/oled/u8g2/u8g2_intersection.d \
./Drivers/oled/u8g2/u8g2_line.d \
./Drivers/oled/u8g2/u8g2_ll_hvline.d \
./Drivers/oled/u8g2/u8g2_polygon.d \
./Drivers/oled/u8g2/u8g2_setup.d \
./Drivers/oled/u8g2/u8x8_8x8.d \
./Drivers/oled/u8g2/u8x8_byte.d \
./Drivers/oled/u8g2/u8x8_cad.d \
./Drivers/oled/u8g2/u8x8_d_ssd1362.d \
./Drivers/oled/u8g2/u8x8_display.d \
./Drivers/oled/u8g2/u8x8_gpio.d \
./Drivers/oled/u8g2/u8x8_setup.d \
./Drivers/oled/u8g2/u8x8_string.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/oled/u8g2/%.o Drivers/oled/u8g2/%.su Drivers/oled/u8g2/%.cyclo: ../Drivers/oled/u8g2/%.c Drivers/oled/u8g2/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/moteus_stm32 -I../Drivers/tmc2240_stm32/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/BSP/STM32G4xx_Nucleo -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../Drivers/oled/include -I../Drivers/oled/u8g2 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-oled-2f-u8g2

clean-Drivers-2f-oled-2f-u8g2:
	-$(RM) ./Drivers/oled/u8g2/oled_font_6x12.cyclo ./Drivers/oled/u8g2/oled_font_6x12.d ./Drivers/oled/u8g2/oled_font_6x12.o ./Drivers/oled/u8g2/oled_font_6x12.su ./Drivers/oled/u8g2/u8g2_arc.cyclo ./Drivers/oled/u8g2/u8g2_arc.d ./Drivers/oled/u8g2/u8g2_arc.o ./Drivers/oled/u8g2/u8g2_arc.su ./Drivers/oled/u8g2/u8g2_bitmap.cyclo ./Drivers/oled/u8g2/u8g2_bitmap.d ./Drivers/oled/u8g2/u8g2_bitmap.o ./Drivers/oled/u8g2/u8g2_bitmap.su ./Drivers/oled/u8g2/u8g2_box.cyclo ./Drivers/oled/u8g2/u8g2_box.d ./Drivers/oled/u8g2/u8g2_box.o ./Drivers/oled/u8g2/u8g2_box.su ./Drivers/oled/u8g2/u8g2_buffer.cyclo ./Drivers/oled/u8g2/u8g2_buffer.d ./Drivers/oled/u8g2/u8g2_buffer.o ./Drivers/oled/u8g2/u8g2_buffer.su ./Drivers/oled/u8g2/u8g2_circle.cyclo ./Drivers/oled/u8g2/u8g2_circle.d ./Drivers/oled/u8g2/u8g2_circle.o ./Drivers/oled/u8g2/u8g2_circle.su ./Drivers/oled/u8g2/u8g2_font.cyclo ./Drivers/oled/u8g2/u8g2_font.d ./Drivers/oled/u8g2/u8g2_font.o ./Drivers/oled/u8g2/u8g2_font.su ./Drivers/oled/u8g2/u8g2_hvline.cyclo ./Drivers/oled/u8g2/u8g2_hvline.d ./Drivers/oled/u8g2/u8g2_hvline.o ./Drivers/oled/u8g2/u8g2_hvline.su ./Drivers/oled/u8g2/u8g2_intersection.cyclo ./Drivers/oled/u8g2/u8g2_intersection.d ./Drivers/oled/u8g2/u8g2_intersection.o ./Drivers/oled/u8g2/u8g2_intersection.su ./Drivers/oled/u8g2/u8g2_line.cyclo ./Drivers/oled/u8g2/u8g2_line.d ./Drivers/oled/u8g2/u8g2_line.o ./Drivers/oled/u8g2/u8g2_line.su ./Drivers/oled/u8g2/u8g2_ll_hvline.cyclo ./Drivers/oled/u8g2/u8g2_ll_hvline.d ./Drivers/oled/u8g2/u8g2_ll_hvline.o ./Drivers/oled/u8g2/u8g2_ll_hvline.su ./Drivers/oled/u8g2/u8g2_polygon.cyclo ./Drivers/oled/u8g2/u8g2_polygon.d ./Drivers/oled/u8g2/u8g2_polygon.o ./Drivers/oled/u8g2/u8g2_polygon.su ./Drivers/oled/u8g2/u8g2_setup.cyclo ./Drivers/oled/u8g2/u8g2_setup.d ./Drivers/oled/u8g2/u8g2_setup.o ./Drivers/oled/u8g2/u8g2_setup.su ./Drivers/oled/u8g2/u8x8_8x8.cyclo ./Drivers/oled/u8g2/u8x8_8x8.d ./Drivers/oled/u8g2/u8x8_8x8.o ./Drivers/oled/u8g2/u8x8_8x8.su ./Drivers/oled/u8g2/u8x8_byte.cyclo ./Drivers/oled/u8g2/u8x8_byte.d ./Drivers/oled/u8g2/u8x8_byte.o ./Drivers/oled/u8g2/u8x8_byte.su ./Drivers/oled/u8g2/u8x8_cad.cyclo ./Drivers/oled/u8g2/u8x8_cad.d ./Drivers/oled/u8g2/u8x8_cad.o ./Drivers/oled/u8g2/u8x8_cad.su ./Drivers/oled/u8g2/u8x8_d_ssd1362.cyclo ./Drivers/oled/u8g2/u8x8_d_ssd1362.d ./Drivers/oled/u8g2/u8x8_d_ssd1362.o ./Drivers/oled/u8g2/u8x8_d_ssd1362.su ./Drivers/oled/u8g2/u8x8_display.cyclo ./Drivers/oled/u8g2/u8x8_display.d ./Drivers/oled/u8g2/u8x8_display.o ./Drivers/oled/u8g2/u8x8_display.su ./Drivers/oled/u8g2/u8x8_gpio.cyclo ./Drivers/oled/u8g2/u8x8_gpio.d ./Drivers/oled/u8g2/u8x8_gpio.o ./Drivers/oled/u8g2/u8x8_gpio.su ./Drivers/oled/u8g2/u8x8_setup.cyclo ./Drivers/oled/u8g2/u8x8_setup.d ./Drivers/oled/u8g2/u8x8_setup.o ./Drivers/oled/u8g2/u8x8_setup.su ./Drivers/oled/u8g2/u8x8_string.cyclo ./Drivers/oled/u8g2/u8x8_string.d ./Drivers/oled/u8g2/u8x8_string.o ./Drivers/oled/u8g2/u8x8_string.su

.PHONY: clean-Drivers-2f-oled-2f-u8g2

