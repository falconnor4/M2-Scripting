# module name: max 8 characters
MODULE_NAME = pixshift
MODULE_OBJS = pixshift.o burst.o ps_core.o ps_jpeg.o ps_cr2.o ps_hw.o ps_tiles.o

# Newer trees (magiclantern_simplified) put objects in a build dir and have no
# Makefile.modules; older ones (crop_rec_4k, on which Crop mood is based) do.
TOP_DIR = ../..
ifneq ($(wildcard $(TOP_DIR)/modules/Makefile.modules),)
include $(TOP_DIR)/modules/Makefile.modules
else
MODULE_OBJS = $(addprefix $(BUILD_DIR)/,pixshift.o burst.o ps_core.o ps_jpeg.o ps_cr2.o ps_hw.o ps_tiles.o)
include $(TOP_DIR)/modules/Makefile
.DEFAULT_GOAL := $(BUILD_DIR)/module_complete
endif
