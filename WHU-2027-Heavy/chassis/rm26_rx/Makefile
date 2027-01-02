# Independent RX-only image. Only clock setup and Error_Handler survive from Core/Src/main.c.
ifeq ($(RELAY),1)
OUT := ../build/rm26_relay
TARGET := $(OUT)/MC02_RM26_RELAY
DEFS := -DRM26_RELAY
else
OUT := ../build/rm26_rx
TARGET := $(OUT)/MC02_RM26_RX_ONLY
endif
HAL := ../Drivers/STM32H7xx_HAL_Driver
CMSIS := ../Drivers/CMSIS
RTOS := ../Middlewares/Third_Party/FreeRTOS/Source
CRC := ../RM2027-LFCore/1_Middleware/Algorithm/CRC
APP := ../RM2027-LFCore/4_Application
PREFIX := arm-none-eabi-
CPU := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
INCS := -I../Core/Inc -I$(CRC) -I$(HAL)/Inc -I$(HAL)/Inc/Legacy -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32H7xx/Include
INCS += -I$(RTOS)/include -I$(RTOS)/CMSIS_RTOS -I$(RTOS)/portable/GCC/ARM_CM4F -I$(APP)/Chassis -I$(APP)/Servo -I$(APP)/Indicator
FLAGS := $(DEFS) $(CPU) -Og -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP --specs=nano.specs -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -DBOARD_ROLE=1 $(INCS)
VPATH := ../Core/Src:$(HAL)/Src:$(CRC):..
MODULES := main monitor system_stm32h7xx stm32h7xx_hal CRC8_CRC16 startup_stm32h723xx
MODULES += $(addprefix stm32h7xx_hal_,cortex flash flash_ex gpio pwr pwr_ex rcc rcc_ex uart uart_ex)
OBJ := $(addprefix $(OUT)/,$(addsuffix .o,$(MODULES)))
LD := ../STM32H723XG_FLASH_modified.ld
.PHONY: all test
all: $(TARGET).elf
	$(PREFIX)objcopy -O ihex $< $(TARGET).hex
	$(PREFIX)objcopy -O binary $< $(TARGET).bin
	$(PREFIX)size $<
$(OUT):
	mkdir -p $@
$(OUT)/main.o: FLAGS += -Dmain=unused_chassis_main
$(OUT)/%.o: %.c Makefile | $(OUT)
	@$(PREFIX)gcc $(FLAGS) -std=gnu11 -c $< -o $@
$(OUT)/monitor.o: monitor.cpp Makefile | $(OUT)
	@$(PREFIX)g++ $(FLAGS) -std=gnu++14 -fno-exceptions -fno-rtti -c $< -o $@
$(OUT)/%.o: %.s Makefile | $(OUT)
	@$(PREFIX)gcc $(CPU) -c $< -o $@
$(TARGET).elf: $(OBJ) $(LD)
	@$(PREFIX)gcc $(CPU) --specs=nano.specs --specs=nosys.specs -T$(LD) $(OBJ) -Wl,-Map=$(TARGET).map,--gc-sections -lm -o $@
HOST_CXX ?= g++
test: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 -I../tests/stubs -I$(CRC) test.cpp $(CRC)/CRC8_CRC16.c -o $(OUT)/test_rx.exe
	$(OUT)/test_rx.exe
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 -I../tests/stubs -I$(CRC) test_relay.cpp $(CRC)/CRC8_CRC16.c -o $(OUT)/test_relay.exe
	$(OUT)/test_relay.exe $(CAPTURE)
-include $(OBJ:.o=.d)
