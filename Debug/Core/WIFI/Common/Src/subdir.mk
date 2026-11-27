################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/WIFI/Common/Src/es_wifi.c \
../Core/WIFI/Common/Src/es_wifi_io.c \
../Core/WIFI/Common/Src/wifi.c 

OBJS += \
./Core/WIFI/Common/Src/es_wifi.o \
./Core/WIFI/Common/Src/es_wifi_io.o \
./Core/WIFI/Common/Src/wifi.o 

C_DEPS += \
./Core/WIFI/Common/Src/es_wifi.d \
./Core/WIFI/Common/Src/es_wifi_io.d \
./Core/WIFI/Common/Src/wifi.d 


# Each subdirectory must supply rules for building sources it contributes
Core/WIFI/Common/Src/%.o Core/WIFI/Common/Src/%.su Core/WIFI/Common/Src/%.cyclo: ../Core/WIFI/Common/Src/%.c Core/WIFI/Common/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32L475xx -c -I../Core/Inc -I../Core/WIFI/Common/Inc -I../Drivers/STM32L4xx_HAL_Driver/Inc -I../Drivers/STM32L4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32L4xx/Include -I../Drivers/CMSIS/Include -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-WIFI-2f-Common-2f-Src

clean-Core-2f-WIFI-2f-Common-2f-Src:
	-$(RM) ./Core/WIFI/Common/Src/es_wifi.cyclo ./Core/WIFI/Common/Src/es_wifi.d ./Core/WIFI/Common/Src/es_wifi.o ./Core/WIFI/Common/Src/es_wifi.su ./Core/WIFI/Common/Src/es_wifi_io.cyclo ./Core/WIFI/Common/Src/es_wifi_io.d ./Core/WIFI/Common/Src/es_wifi_io.o ./Core/WIFI/Common/Src/es_wifi_io.su ./Core/WIFI/Common/Src/wifi.cyclo ./Core/WIFI/Common/Src/wifi.d ./Core/WIFI/Common/Src/wifi.o ./Core/WIFI/Common/Src/wifi.su

.PHONY: clean-Core-2f-WIFI-2f-Common-2f-Src

