# MC02 monitor. Reuse vendor sources by name, never chassis objects or application tasks.
OUT := build
IMAGES := $(filter 1,$(FOLLOW) $(TRACE) $(CALIBRATION) $(DM_QUERY) $(TEACH) $(UNIFIED))
ifneq ($(words $(IMAGES)),0)
ifneq ($(words $(IMAGES)),1)
$(error Choose one arm image)
endif
endif
ifeq ($(UNIFIED),1)
OUT := build/unified
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Unified
DEFS := -DARM_UNIFIED
else ifeq ($(TEACH),1)
OUT := build/teach
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Teach
DEFS := -DARM_TEACH
else ifeq ($(FOLLOW),1)
OUT := build/follow
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Follow
DEFS := -DARM_FOLLOW
else ifeq ($(TRACE),1)
ifneq ($(filter 1,$(CALIBRATION) $(DM_QUERY)),)
$(error TRACE is a separate status recorder)
endif
OUT := build/trace
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Trace
DEFS := -DARM_TRACE
else ifeq ($(CALIBRATION),1)
ifeq ($(DM_QUERY),1)
$(error Choose either CALIBRATION or DM_QUERY)
endif
OUT := build/calibration
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Calibration
DEFS := -DARM_DM_QUERY -DARM_CALIBRATION
else ifeq ($(DM_QUERY),1)
OUT := build/dm_query
TARGET := $(OUT)/WHU_2027_Heavy_Arm_DM_Query
DEFS := -DARM_DM_QUERY
else
TARGET := $(OUT)/WHU_2027_Heavy_Arm_Monitor
endif
BSP := ../chassis
HAL := $(BSP)/Drivers/STM32H7xx_HAL_Driver
CMSIS := $(BSP)/Drivers/CMSIS
RTOS := $(BSP)/Middlewares/Third_Party/FreeRTOS/Source
CRC := $(BSP)/RM2027-LFCore/1_Middleware/Algorithm/CRC
APP := RM2027-LFCore/4_Application/Arm
LD_SCRIPT := $(BSP)/STM32H723XG_FLASH_modified.ld
PREFIX := arm-none-eabi-
HOST_CXX ?= g++
CPU := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
INCS := -I$(APP) -I../shared -I$(CRC)
FLAGS := $(DEFS) $(CPU) -Og -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP --specs=nano.specs \
 -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -DBOARD_ROLE=3 $(INCS) \
 -I$(BSP)/Core/Inc -I$(HAL)/Inc -I$(HAL)/Inc/Legacy -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32H7xx/Include \
 -I$(RTOS)/include -I$(RTOS)/CMSIS_RTOS -I$(RTOS)/portable/GCC/ARM_CM4F

vpath %.c  Core/Src:$(APP):$(BSP)/Core/Src:$(HAL)/Src:$(CRC):$(RTOS):$(RTOS)/CMSIS_RTOS:$(RTOS)/portable/GCC/ARM_CM4F:$(RTOS)/portable/MemMang
vpath %.cpp $(APP)
vpath %.s $(BSP)
HAL_MODULES := cortex dma dma_ex fdcan flash flash_ex gpio pwr pwr_ex rcc rcc_ex tim tim_ex uart uart_ex
MODULES := main freertos arm_irq syscalls sysmem system_stm32h7xx stm32h7xx_hal_msp stm32h7xx_hal_timebase_tim \
 usart fdcan stm32h7xx_hal $(addprefix stm32h7xx_hal_,$(HAL_MODULES)) \
 tasks queue list timers event_groups stream_buffer heap_4 port cmsis_os CRC8_CRC16 app_arm startup_stm32h723xx
ifeq ($(TEACH),1)
MODULES := $(filter-out app_arm,$(MODULES)) app_teach dvc_ws2812
FLAGS += -I$(BSP)/RM2027-LFCore/2_Device/WS2812
vpath %.cpp $(BSP)/RM2027-LFCore/2_Device/WS2812
$(TARGET).elf: teach.ld
LD_SCRIPT := teach.ld
else ifeq ($(UNIFIED),1)
MODULES := $(filter-out app_arm,$(MODULES)) app_arm_unified dvc_ws2812 arm_status dvc_buzzer tim
FLAGS += -I$(BSP)/RM2027-LFCore/2_Device/WS2812 -I$(BSP)/RM2027-LFCore/2_Device/Buzzer
vpath %.cpp $(BSP)/RM2027-LFCore/2_Device/WS2812:$(BSP)/RM2027-LFCore/2_Device/Buzzer
$(TARGET).elf: teach.ld
LD_SCRIPT := teach.ld
else ifneq ($(DM_QUERY),1)
DEV := $(BSP)/RM2027-LFCore/2_Device
FLAGS += -I$(DEV)/WS2812 -I$(DEV)/Buzzer
vpath %.cpp $(DEV)/WS2812:$(DEV)/Buzzer
MODULES += tim dvc_ws2812 dvc_buzzer arm_status
endif
OBJ := $(addprefix $(OUT)/,$(addsuffix .o,$(MODULES)))
.PHONY: all board-arm test
all: board-arm
board-arm: $(TARGET).elf $(TARGET).bin $(TARGET).hex
	$(PREFIX)size $(TARGET).elf
$(OUT):
	mkdir -p $@
$(OUT)/%.o: %.c Makefile | $(OUT)
	@$(PREFIX)gcc $(FLAGS) -std=gnu11 -c $< -o $@
$(OUT)/%.o: %.cpp Makefile | $(OUT)
	@$(PREFIX)g++ $(FLAGS) -std=gnu++14 -fno-exceptions -fno-rtti -fno-threadsafe-statics -c $< -o $@
$(OUT)/%.o: %.s Makefile | $(OUT)
	@$(PREFIX)gcc $(CPU) -c $< -o $@
$(TARGET).elf: $(OBJ) $(LD_SCRIPT)
	@$(PREFIX)gcc $(CPU) --specs=nano.specs --specs=nosys.specs -T$(LD_SCRIPT) $(OBJ) -Wl,-Map=$(TARGET).map,--gc-sections -lm -o $@
$(TARGET).bin: $(TARGET).elf
	$(PREFIX)objcopy -O binary $< $@
$(TARGET).hex: $(TARGET).elf
	$(PREFIX)objcopy -O ihex $< $@
test: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 -I$(BSP)/tests/stubs $(INCS) tests/test_arm.cpp $(CRC)/CRC8_CRC16.c -o $(OUT)/test_arm.exe
	./$(OUT)/test_arm.exe
ifeq ($(CALIBRATION),1)
test: test-calibration
.PHONY: test-calibration
test-calibration: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 $(INCS) tests/test_calibration.cpp -o $(OUT)/test_calibration.exe
	./$(OUT)/test_calibration.exe
endif
ifeq ($(TRACE),1)
test: test-trace
.PHONY: test-trace
test-trace: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 $(INCS) tests/test_trace.cpp -o $(OUT)/test_trace.exe
	./$(OUT)/test_trace.exe
endif
ifeq ($(FOLLOW),1)
test: test-follow
.PHONY: test-follow
test-follow: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 $(INCS) tests/test_follow.cpp -o $(OUT)/test_follow.exe
	./$(OUT)/test_follow.exe
endif
ifeq ($(TEACH),1)
test: test-teach
.PHONY: test-teach
test-teach: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 $(INCS) tests/test_teach.cpp -o $(OUT)/test_teach.exe
	./$(OUT)/test_teach.exe
endif
ifeq ($(UNIFIED),1)
test: test-unified
.PHONY: test-unified
test-unified: | $(OUT)
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 -I$(BSP)/tests/stubs $(INCS) tests/test_follow.cpp $(CRC)/CRC8_CRC16.c -o $(OUT)/test_follow.exe
	./$(OUT)/test_follow.exe
	$(HOST_CXX) -std=c++14 -Wall -Wextra -Werror -O2 -I$(BSP)/tests/stubs $(INCS) tests/test_teach.cpp -o $(OUT)/test_teach.exe
	./$(OUT)/test_teach.exe
endif
-include $(OBJ:.o=.d)
