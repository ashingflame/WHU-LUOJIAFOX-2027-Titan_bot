#######################################
# LuojiaFox RM2027 LFCore makefile
#######################################

# LFCore is C++; generated HAL and RTOS C sources remain in the top-level Makefile.

# Optimize control code while retaining finite/NaN semantics. Override LFCORE_OPT=-Og for stepping.
LFCORE_OPT ?= -O3
LFCORE_PROFILE ?= 0
$(BUILD_DIR)/$(CORE_DIR)/%.o: CPPFLAGS += $(LFCORE_OPT) -fno-math-errno -DLFCORE_PROFILE=$(LFCORE_PROFILE)

CPP_SOURCES += \
$(wildcard $(CORE_DIR)/1_Middleware/*/*.cpp) \
$(wildcard $(CORE_DIR)/1_Middleware/*/*/*.cpp) \
$(wildcard $(CORE_DIR)/2_Device/*/*.cpp) \
$(wildcard $(CORE_DIR)/4_Application/*/*.cpp) \
$(wildcard $(CORE_DIR)/3_LuojiaFox/*.cpp) \
$(wildcard $(CORE_DIR)/3_LuojiaFox/*/*.cpp) \
$(wildcard $(CORE_DIR)/core_template.cpp)

C_SOURCES += \
$(wildcard $(CORE_DIR)/1_Middleware/*/*.c) \
$(wildcard $(CORE_DIR)/1_Middleware/*/*/*.c)

# 仅选择本板使用的 LFCore 模块。保留模板其他应用源码，不连接哨兵的串口板间链路。
ifeq ($(BOARD_ROLE),2)
CPP_SOURCES := $(filter Core/Src/% %/alg_basic.cpp $(CORE_DIR)/1_Middleware/Algorithm/LPF/% \
    $(CORE_DIR)/1_Middleware/Algorithm/PID/% $(CORE_DIR)/1_Middleware/Driver/CAN/% \
    $(CORE_DIR)/1_Middleware/Driver/SPI/% $(CORE_DIR)/1_Middleware/Driver/GPIO/% \
    $(CORE_DIR)/2_Device/BMI088/% $(CORE_DIR)/2_Device/BSP/% \
    %/dvc_motor.cpp %/dvc_dji_motor.cpp %/lf_core.cpp \
    $(CORE_DIR)/4_Application/INS/% $(CORE_DIR)/4_Application/Gimbal/% \
    $(CORE_DIR)/2_Device/WS2812/% $(CORE_DIR)/4_Application/Indicator/%,$(CPP_SOURCES))
C_SOURCES := $(filter-out $(CORE_DIR)/%,$(C_SOURCES)) \
    $(filter %/alg_mahony.c %/CRC8_CRC16.c,$(C_SOURCES))
endif

LFCORE_OBJECTS := $(addprefix $(BUILD_DIR)/,$(filter $(CORE_DIR)/%,$(CPP_SOURCES:.cpp=.o)))
$(LFCORE_OBJECTS): $(CORE_DIR)/RM2027-LFCore.mk Core.mk

# 获取所有子目录（用于头文件包含路径）
MIDDLEWARE_SUBDIRS := \
$(patsubst %/,%,$(filter %/,$(wildcard $(CORE_DIR)/1_Middleware/*/))) \
$(patsubst %/,%,$(filter %/,$(wildcard $(CORE_DIR)/1_Middleware/*/*/)))

DEVICE_SUBDIRS := \
$(patsubst %/,%,$(filter %/,$(wildcard $(CORE_DIR)/2_Device/*/)))

APP_SUBDIRS := \
$(patsubst %/,%,$(filter %/,$(wildcard $(CORE_DIR)/4_Application/*/)))

LUOJIAFOX_SUBDIRS := \
$(wildcard $(CORE_DIR)/3_LuojiaFox) \
$(patsubst %/,%,$(filter %/,$(wildcard $(CORE_DIR)/3_LuojiaFox/*/)))

C_INCLUDES += \
-I$(CORE_DIR) \
$(addprefix -I,$(MIDDLEWARE_SUBDIRS)) \
$(addprefix -I,$(DEVICE_SUBDIRS)) \
$(addprefix -I,$(APP_SUBDIRS)) \
$(addprefix -I,$(LUOJIAFOX_SUBDIRS))
