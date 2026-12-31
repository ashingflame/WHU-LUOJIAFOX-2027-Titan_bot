#######################################
# LuojiaFox RM2027 LFCore makefile
#######################################

# LFCore is C++; generated HAL and RTOS C sources remain in the top-level Makefile.

# Optimize control code while retaining finite/NaN semantics. Override LFCORE_OPT=-Og for stepping.
LFCORE_OPT ?= -O3
LFCORE_PROFILE ?= 0
$(BUILD_DIR)/$(CORE_DIR)/%.o: CPPFLAGS += $(LFCORE_OPT) -fno-math-errno -DLFCORE_PROFILE=$(LFCORE_PROFILE)

# VT13 使用 LFCore 自带的 CRC16。板间角度走独立 CAN，不启动哨兵串口板间任务。
CRC_SRC := $(CORE_DIR)/1_Middleware/Algorithm/CRC/CRC8_CRC16.c
C_SOURCES += $(CRC_SRC)
CPP_SOURCES += \
$(CORE_DIR)/1_Middleware/Driver/CAN/bsp_can.cpp \
$(CORE_DIR)/1_Middleware/Algorithm/PID/alg_pid.cpp \
$(CORE_DIR)/2_Device/Motor/dvc_motor.cpp \
$(CORE_DIR)/2_Device/Motor/dvc_dji_motor.cpp \
$(CORE_DIR)/2_Device/WS2812/dvc_ws2812.cpp \
$(CORE_DIR)/2_Device/Servo/dvc_servo.cpp \
$(CORE_DIR)/2_Device/HeadPower/dvc_head_power.cpp \
$(CORE_DIR)/4_Application/Indicator/app_indicator.cpp \
$(CORE_DIR)/4_Application/Servo/app_servo.cpp \
$(wildcard $(CORE_DIR)/4_Application/Chassis/*.cpp)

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
