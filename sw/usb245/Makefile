all: sc64stream.z64

BUILD_DIR = build
include $(N64_INST)/include/n64.mk

OBJS = $(BUILD_DIR)/main.o $(BUILD_DIR)/rsp_expand.o $(BUILD_DIR)/rsp_dct.o

sc64stream.z64: N64_ROM_TITLE = "SC64STREAM"
$(BUILD_DIR)/sc64stream.elf: $(OBJS)

clean:
	rm -rf $(BUILD_DIR) *.z64

-include $(wildcard $(BUILD_DIR)/*.d)

.PHONY: all clean
